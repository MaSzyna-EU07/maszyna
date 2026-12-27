"""The signatures crashes are grouped by, and the reading of minidump-stackwalk's output (python -m unittest)."""

import json
import sys
import unittest
import zipfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from crashlib import Frame, normalize_function, open_report, parse_walk, signature_of, signature_without_dump  # noqa: E402
from working_folder import working_folder  # noqa: E402


def frame(module, function="", index=0, offset="0x10"):
    return Frame(index=index, module=module, function=function, file="", line=None, offset=offset, trust="cfi")


class Signatures(unittest.TestCase):
    def test_the_same_fault_from_different_builds_groups_together(self):
        first = [frame("eu07-x64_2026-11-01_673009a1.exe", "TTrack::Render(int) const + 0x1f", 0),
                 frame("eu07-x64_2026-11-01_673009a1.exe", "scene::basic_section::render(gfx::context&)", 1),
                 frame("eu07-x64_2026-11-01_673009a1.exe", "opengl46_renderer::Render_pass(int)", 2)]
        second = [frame("eu07-x64_2026-12-02_dcd9ce33d.exe", "TTrack::Render(int) const + 0x2a", 0),
                  frame("eu07-x64_2026-12-02_dcd9ce33d.exe", "scene::basic_section::render(gfx::context&)", 1),
                  frame("eu07-x64_2026-12-02_dcd9ce33d.exe", "opengl46_renderer::Render_pass(int)", 2)]
        self.assertEqual(signature_of(first).text, signature_of(second).text)
        self.assertTrue(signature_of(first).in_our_code)

    def test_a_crash_in_a_driver_is_signed_by_our_frames_and_names_the_driver_apart(self):
        frames = [frame("nvoglv64.dll", "", 0), frame("nvoglv64.dll", "", 1), frame("opengl32.dll", "", 2),
                  frame("eu07.exe", "gl::program::link()", 3), frame("eu07.exe", "gl::shader_manager::load(std::string const&)", 4),
                  frame("eu07.exe", "opengl46_renderer::Init()", 5), frame("eu07.exe", "main", 6)]
        signature = signature_of(frames)
        self.assertFalse(signature.in_our_code)
        self.assertEqual(signature.crash_module, "nvoglv64.dll")
        self.assertEqual(signature.external_modules, ["nvoglv64.dll", "opengl32.dll"])
        self.assertEqual(signature.our_frames, ["gl::program::link", "gl::shader_manager::load", "opengl46_renderer::Init"])
        self.assertTrue(signature.text.startswith("nvoglv64.dll > gl::program::link"))

    def test_without_a_frame_of_ours(self):
        self.assertEqual(signature_of([frame("ntdll.dll"), frame("kernel32.dll")]).text, "ntdll.dll (no frame of ours)")
        self.assertEqual(signature_of([]).text, "(no stack)")

    def test_frames_without_symbols_are_kept_by_their_offsets(self):
        signature = signature_of([frame("eu07.exe", "", 0, "0x4a1b2c"), frame("eu07.exe", "main", 1)])
        self.assertEqual(signature.our_frames, ["eu07.exe+0x4a1b2c", "main"])

    def test_names_lose_what_changes_between_builds(self):
        self.assertEqual(normalize_function("std::vector<int,std::allocator<int> >::push_back(int const &) + 0x12"), "std::vector<T>::push_back")
        self.assertEqual(normalize_function("`anonymous namespace'::helper(void)"), "(anonymous namespace)::helper")
        self.assertEqual(normalize_function("Foo::bar(int) const"), "Foo::bar")


class Walks(unittest.TestCase):
    def test_the_output_of_minidump_stackwalk(self):
        output = {
            "crash_info": {"type": "EXCEPTION_ACCESS_VIOLATION_WRITE", "address": "0x10", "crashing_thread": 0},
            "crashing_thread": {"frames": [
                {"frame": 0, "module": "eu07.exe", "function": "crashdump::TriggerCrashTest(crashdump::CrashTestMoment)",
                 "file": "D:\\a\\maszyna\\utilities\\crashdump_format.cpp", "line": 312, "module_offset": "0x1234", "trust": "context"},
                {"frame": 1, "module": "eu07.exe", "function": "eu07_application::init(int,char * *)", "line": 520, "trust": "cfi"}]},
            "modules": [{"filename": "eu07.exe", "missing_symbols": False}, {"filename": "nvoglv64.dll", "missing_symbols": True}],
        }
        walk = parse_walk(output)
        self.assertEqual(walk.crash_type, "EXCEPTION_ACCESS_VIOLATION_WRITE")
        self.assertEqual(len(walk.frames), 2)
        self.assertEqual(walk.frames[0].line, 312)
        self.assertIn("crashdump_format.cpp:312", walk.frames[0].describe())
        self.assertEqual(walk.missing_symbols, ["nvoglv64.dll"])
        self.assertEqual(signature_of(walk.frames).our_frames[0], "crashdump::TriggerCrashTest")


class Reports(unittest.TestCase):
    def test_a_zipped_report_is_read_and_one_without_a_dump_is_signed_by_how_it_ended(self):
        with working_folder() as folder:
            archive = Path(folder) / "report.zip"
            data = {"schema": "eu07.crash/1", "short_id": "MSZ-7K3FQ-9QX2M", "kind": "no_dump",
                    "exception": {"code": "0xcfffffff"}, "session": {"phase": "scenery_loading"}}
            with zipfile.ZipFile(archive, "w") as packed:
                packed.writestr("crash.json", json.dumps(data))
            report = open_report(archive)
            self.assertEqual(report.short_id, "MSZ-7K3FQ-9QX2M")
            self.assertIsNone(report.dump)
            self.assertEqual(signature_without_dump(report).text, "no dump: 0xcfffffff in scenery_loading")

    def test_a_zip_reaching_out_of_its_folder_is_refused(self):
        with working_folder() as folder:
            archive = Path(folder) / "evil.zip"
            with zipfile.ZipFile(archive, "w") as packed:
                packed.writestr("../outside.json", "{}")
            with self.assertRaises(ValueError):
                open_report(archive)

    def test_a_damaged_zip_is_told_by_a_value_error_whatever_packed_it(self):
        methods = [zipfile.ZIP_STORED, zipfile.ZIP_DEFLATED, zipfile.ZIP_BZIP2, zipfile.ZIP_LZMA]
        if hasattr(zipfile, "ZIP_ZSTANDARD"):
            methods.append(zipfile.ZIP_ZSTANDARD)
        text = json.dumps({"schema": "eu07.crash/1", "modules": [f"module{index * 7919 % 1009}.dll" for index in range(400)]})
        with working_folder() as folder:
            archive = Path(folder) / "report.zip"
            for method in methods:
                with zipfile.ZipFile(archive, "w", method) as packed:
                    packed.writestr("crash.json", text)
                whole = archive.read_bytes()
                for place in range(55, 155, 7):  # in the packed data, past the name of the file and the header of LZMA
                    damaged = bytearray(whole)
                    damaged[place] ^= 0xFF
                    archive.write_bytes(damaged)
                    with self.subTest(method=method, place=place), self.assertRaises(ValueError):
                        open_report(archive)


if __name__ == "__main__":
    unittest.main()
