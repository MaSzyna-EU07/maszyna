"""python3 -m unittest discover -s tools/macos"""

import tempfile
import unittest
from pathlib import Path

from install_gog import merge, windows_only


class WindowsOnly(unittest.TestCase):
    def test_what_only_windows_runs_is_left_out(self):
        for path in ["eu07.exe", "OpenAL32.DLL", "eu07.pdb", "eu07.map", "!kasuj_txt_dat_dmp.bat", "bin_win_x64.zip",
                     "python64", "python64/Lib/os.py", "__redist/ISI/scriptinterpreter.exe", "tmp/xdelta3.exe",
                     "commonappdata", "programy_na_potrzeby_symulatora/podglad_scn/podglad.exe"]:
            self.assertTrue(windows_only(Path(path)), path)

    def test_the_game_data_stays(self):
        for path in ["scenery", "scenery/zwierzyniec_sm42.scn", "eu07.ini", "lang/pl.po", "python/local/x.py", "textures",
                     "scenery/a.map", "models/tool.exe.txt", "webcache.zip", "goggame-1081698491.info"]:
            self.assertFalse(windows_only(Path(path)), path)


class Merge(unittest.TestCase):
    def test_moves_what_is_missing_and_keeps_what_is_there(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root / "app/scripts/kilometry").mkdir(parents=True)
            (root / "app/scripts/kilometry/a.txt").write_text("new")
            (root / "app/scripts/b.py").write_text("from app")
            (root / "scripts").mkdir()
            (root / "scripts/b.py").write_text("game")
            merge(root / "app", root)
            self.assertEqual((root / "scripts/kilometry/a.txt").read_text(), "new")
            self.assertEqual((root / "scripts/b.py").read_text(), "game")


if __name__ == "__main__":
    unittest.main()
