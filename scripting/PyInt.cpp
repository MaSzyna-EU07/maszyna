/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "scripting/PyInt.h"
#include "stdafx.h"

#include "application/application.h"
#include "scripting/pythonimage.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/datanumber.h"
#include "utilities/dictionary.h"

#ifdef __GNUC__
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wwrite-strings"
#endif
#include <simulation/simulation.h>
#include "vehicle/Train.h"

#include <mutex>
#include <vector>
#include <format>

namespace
{

// the commands the screens sent, from the workers of python, waiting for the main thread (python_taskqueue::update()): the queue of
// the commands of the simulation isn't to be touched from another thread
std::mutex &pendingCommandsMutex()
{
	static std::mutex mutex;
	return mutex;
}

// a command of a screen, with the name it was sent by, for the log
struct PendingCommand
{
	command_data data;
	std::string name;
};

std::vector<PendingCommand> &pendingCommands()
{
	static std::vector<PendingCommand> commands;
	return commands;
}

// the folders site.addsitepackages() puts on sys.path (python64 and python64\Lib\site-packages on Windows,
// lib/python3.x/site-packages elsewhere), the same way, but without running the .pth files in them. importing site
// doesn't run its main() when the interpreter was started without it
constexpr char const *site_packages_code = R"(
import os, site, sys
_known = {site.makepath(_path)[1] for _path in sys.path if _path}
for _folder in site.getsitepackages():
    if os.path.isdir(_folder):
        _folder, _case = site.makepath(_folder)
        if _case not in _known:
            sys.path.append(_folder)
            _known.add(_case)
)";

// appends the folders of the installed packages (site-packages) of the interpreter to sys.path, as the site module does,
// but without running the .pth files in them. returns false when they couldn't be told or added
auto add_site_packages() -> bool
{
	PyObject *globals = PyDict_New();
	PyObject *result = globals != nullptr ? PyRun_String(site_packages_code, Py_file_input, globals, globals) : nullptr;
	bool const added = result != nullptr;
	Py_XDECREF(result);
	Py_XDECREF(globals);
	PyErr_Clear();
	return added;
}

// the file a script is in, looked for in the path given and then in python/local, and its text. no file name when there's none
auto read_script(std::string_view File, std::string_view Path) -> std::pair<std::string, std::string>
{
	std::string const file{File};
	auto const [filepath, fileextension]{FileExists({std::string{Path} + file, "python/local/" + file}, {".py"})};
	if (filepath.empty())
	{
		return {};
	}
	auto filename{FileOnDisk(filepath + fileextension)};
	std::ifstream inputfile{filename};
	std::string input;
	input.assign(std::istreambuf_iterator<char>(inputfile), std::istreambuf_iterator<char>());
	return {std::move(filename), std::move(input)};
}

// the builtins of the screens, before any is loaded: a copy of python's own, the names of the screens to be added to it
auto screen_builtins() -> PyObject *
{
	auto *builtinsmodule{PyImport_ImportModule("builtins")};
	if (builtinsmodule == nullptr)
	{
		return nullptr;
	}
	auto *builtins{PyDict_Copy(PyModule_GetDict(builtinsmodule))};
	Py_DECREF(builtinsmodule);
	return builtins;
}

// the names a screen defined go to the builtins of the screens, for those that read them without defining them. those of
// abstractscreenrenderer (and __builtins__, __name__) stay as each screen has them, even where the screen rebound them,
// and so do python's own builtins: a screen defining its own max() or round() keeps it to itself
void share_screen_names(PyObject *Globals, PyObject *Main, PyObject *Builtins)
{
	auto *pythonbuiltinsmodule{PyImport_ImportModule("builtins")};
	if (pythonbuiltinsmodule == nullptr)
	{
		PyErr_Clear();
		return;
	}
	auto *pythonbuiltins{PyModule_GetDict(pythonbuiltinsmodule)}; // borrowed
	PyObject *name{nullptr};
	PyObject *value{nullptr};
	Py_ssize_t position{0};
	while (PyDict_Next(Globals, &position, &name, &value) != 0)
	{
		if (PyDict_Contains(Main, name) != 0 || PyDict_Contains(pythonbuiltins, name) != 0)
		{
			continue;
		}
		if (PyDict_SetItem(Builtins, name, value) != 0)
		{
			PyErr_Clear();
		}
	}
	Py_DECREF(pythonbuiltinsmodule);
}

// a parameter of a command a screen sends, "name;param1;param2": one which isn't a number is logged and taken as 0,
// instead of std::stoi throwing out of the screen renderer and ending the game
int command_parameter(std::string const &Command, std::size_t const First, std::size_t const Count = std::string::npos)
{
	return data_number::read_or(Command.substr(First, Count), 0, "parameter", std::format(R"(command "{}" of a python screen)", Command), logtype::generic);
}

} // namespace

namespace
{
// readies the target for an image of the size. its mutex is held by the caller. returns: whether the image it had was of another size
bool resize_image(python_rt &Target, int const Width, int const Height)
{
	auto const resized{Target.image.empty() || Target.width != Width || Target.height != Height};
	Target.image.resize(static_cast<std::size_t>(Width) * static_cast<std::size_t>(Height) * 4u);
	Target.width = Width;
	Target.height = Height;
	Target.components = GL_RGBA;
	Target.format = GL_SRGB8_ALPHA8;
	Target.timestamp = std::chrono::high_resolution_clock::now();
	return resized;
}

// the image from the memory of Pillow into the target. false when it can't be read so: an older Pillow, an image of other pixels
// than RGB and RGBA, or a large one (over 16 MB), which Pillow keeps in pieces
bool copy_image(PyObject *Image, python_rt &Target, int const Width, int const Height)
{
	auto *mode{PyObject_GetAttrString(Image, "mode")};
	auto const *modename{mode != nullptr ? PyUnicode_AsUTF8(mode) : nullptr};
	std::string const pixelmode{modename != nullptr ? modename : ""};
	Py_XDECREF(mode);

	PyObject *shown{nullptr}; // (schema, array), which hold the memory of the image
	std::uint8_t const *pixels{nullptr};
	if (pixelmode == "RGB" || pixelmode == "RGBA")
		shown = PyObject_CallMethod(Image, "__arrow_c_array__", nullptr);
	if (shown != nullptr && PyTuple_Check(shown) && PyTuple_Size(shown) == 2)
	{
		auto const *schema{static_cast<python_image::ArrowSchema const *>(PyCapsule_GetPointer(PyTuple_GetItem(shown, 0), "arrow_schema"))};
		auto const *array{schema != nullptr ? static_cast<python_image::ArrowArray const *>(PyCapsule_GetPointer(PyTuple_GetItem(shown, 1), "arrow_array")) : nullptr};
		if (array != nullptr)
			pixels = python_image::FindPixels(*schema, *array, Width, Height);
	}
	// not an error of the screen: its image goes the other way
	PyErr_Clear();

	if (pixels != nullptr)
	{
		// the lock may be held by the drawing thread for a whole upload: waited for without the gil
		Py_BEGIN_ALLOW_THREADS
		{
			std::scoped_lock guard(Target.mutex);
			auto const resized{resize_image(Target, Width, Height)};
			if (auto const changed{python_image::CopyFlipped(pixels, Width, Height, pixelmode == "RGB", Target.image)}; resized || changed)
				++Target.imageSerial;
		}
		Py_END_ALLOW_THREADS
	}
	Py_XDECREF(shown);
	return pixels != nullptr;
}

// the bytes of an image, already turned, into the target
void copy_bytes(PyObject *Bytes, python_rt &Target, int const Width, int const Height)
{
	auto const expected{static_cast<std::size_t>(Width) * static_cast<std::size_t>(Height) * 4u};
	Py_ssize_t size = 0;
	char *data = nullptr;
	if (PyBytes_AsStringAndSize(Bytes, &data, &size) != 0 || data == nullptr)
	{
		ErrorLog("Python screen renderer: output is not a valid byte buffer");
		return;
	}
	if (size < static_cast<Py_ssize_t>(expected))
	{
		ErrorLog(std::format("Python screen renderer: output buffer too small ({} bytes, expected {})", size, expected));
		return;
	}
	// the lock may be held by the drawing thread for a whole upload: waited for without the gil. the bytes stay
	// valid without it, the object is immutable and held by its reference in the caller
	Py_BEGIN_ALLOW_THREADS
	{
		std::scoped_lock guard(Target.mutex);
		if (auto const resized{resize_image(Target, Width, Height)}; resized || std::memcmp(Target.image.data(), data, expected) != 0)
		{
			std::memcpy(Target.image.data(), data, expected);
			++Target.imageSerial;
		}
	}
	Py_END_ALLOW_THREADS
}

// puts the value into the dictionary, which takes a reference of its own to it; one which couldn't be made is left out
void put_value(PyObject *Dictionary, std::string const &Name, PyObject *Value)
{
	if (Value == nullptr)
	{
		PyErr_Clear();
		return;
	}
	PyDict_SetItemString(Dictionary, Name.c_str(), Value);
	Py_DECREF(Value);
}

// Nazwy scenerii/wagonow (asName, SceneryFile, asCarName, cCode...) moga
// byc albo w UTF-8, albo w starym kodowaniu Windows-1250. PyUnicode_FromString
// wymaga POPRAWNEGO UTF-8 - dla nie-UTF-8 zwracalo NULL, a potem
// PyDict_SetItemString(dict, key, NULL) robilo Py_INCREF na NULL -> crash.
//
// Strategia: najpierw probujemy UTF-8 (strict). Jesli sie nie uda - probujemy
// cp1250. Jesli oba zawioda - pomijamy klucz, ale nie wywracamy symulatora.
PyObject *decode_text(std::string const &Text)
{
	char const *const str{Text.c_str()};
	Py_ssize_t const len{static_cast<Py_ssize_t>(Text.size())};

	auto *value{PyUnicode_DecodeUTF8(str, len, "strict")};
	if (value == nullptr)
	{
		PyErr_Clear();
		value = PyUnicode_Decode(str, len, "cp1250", "strict");
	}
	return value;
}

PyObject *point_list(std::vector<glm::vec2> const &Points)
{
	PyObject *list = PyList_New(Points.size());

	for (size_t i = 0; i < Points.size(); i++)
	{
		auto const &vec = Points[i];
		WriteLog("passing " + glm::to_string(vec));

		PyObject *tuple = PyTuple_New(2);
		PyTuple_SetItem(tuple, 0, PyGetFloat(vec.x)); // steals ref
		PyTuple_SetItem(tuple, 1, PyGetFloat(vec.y)); // steals ref

		PyList_SetItem(list, i, tuple); // steals ref
	}
	return list;
}

// the input of a screen as a python dictionary; null when there's no memory for it
PyObject *input_dictionary(dictionary_source const &Input)
{
	auto *input = PyDict_New();
	if (input == nullptr)
	{
		return nullptr;
	}
	for (auto const &[dataname, datavalue] : Input.floats)
	{
		put_value(input, dataname, PyGetFloat(datavalue));
	}
	for (auto const &[dataname, datavalue] : Input.integers)
	{
		put_value(input, dataname, PyLong_FromLong(datavalue));
	}
	for (auto const &[dataname, datavalue] : Input.bools)
	{
		// Py_True / Py_False sa niesmiertelne, ale PyDict_SetItemString i tak
		// pobiera wlasna referencje - nie zwalniamy
		auto *value{PyGetBool(datavalue)};
		PyDict_SetItemString(input, dataname.c_str(), value);
	}
	for (auto const &[dataname, datavalue] : Input.strings)
	{
		put_value(input, dataname, decode_text(datavalue));
	}
	for (auto const &[dataname, datavalue] : Input.vec2_lists)
	{
		put_value(input, dataname, point_list(datavalue));
	}
	return input;
}

// the image a renderer made into the target, from its memory where it can be read so, or from its bytes
void take_output(PyObject *Renderer, PyObject *Output, python_rt &Target, int const Width, int const Height)
{
	if (PyBytes_Check(Output))
	{
		copy_bytes(Output, Target, Width, Height);
		return;
	}
	if (copy_image(Output, Target, Width, Height))
		return;
	if (auto *bytes{PyObject_CallMethod(Renderer, "image_bytes", "O", Output)}; bytes != nullptr)
	{
		copy_bytes(bytes, Target, Width, Height);
		Py_DECREF(bytes);
	}
}

// puts a command of a screen, "name", "name;param1" or "name;param1;param2", in the queue for the main thread
void queue_command(std::string const &Command)
{
	std::string baseCmd;
	int p1 = 0;
	int p2 = 0;

	if (size_t pos1 = Command.find(';'); pos1 == std::string::npos)
	{
		baseCmd = Command;
	}
	else
	{
		baseCmd = Command.substr(0, pos1);

		size_t pos2 = Command.find(';', pos1 + 1);
		if (pos2 == std::string::npos)
		{
			p1 = command_parameter(Command, pos1 + 1);
		}
		else
		{
			p1 = command_parameter(Command, pos1 + 1, pos2 - pos1 - 1);
			p2 = command_parameter(Command, pos2 + 1);
		}
	}

	auto it = simulation::commandMap.find(baseCmd);
	if (it == simulation::commandMap.end())
	{
		ErrorLog("Python: Command [" + baseCmd + "] not found!");
		return;
	}
	command_data cd{};
	cd.command = it->second;
	cd.action = GLFW_PRESS;
	cd.param1 = p1;
	cd.param2 = p2;
	cd.location = glm::vec3{0.0f};

	std::scoped_lock lock(pendingCommandsMutex());
	pendingCommands().emplace_back(cd, baseCmd);
}

// starts the interpreter with the modules of the folder. returns: whether it runs
bool start_interpreter(wchar_t const *Home)
{
	// Py_SetPythonHome / Py_InitializeEx are deprecated since Python 3.11.
	// Use the PyConfig init API (PEP 587) instead.
	PyConfig config;
	PyConfig_InitPythonConfig(&config);
	config.install_signal_handlers = 0; // matches former Py_InitializeEx(0)
	// no site module: besides putting site-packages on sys.path it runs every .pth file there, and those an older
	// install left in the game folder (easy-install.pth of a Python 2.7 one) put its Pillow ahead of the one the game
	// comes with, so the import failed and no screen was drawn. add_site_packages() puts the folders on sys.path instead
	config.site_import = 0;

	PyStatus status = PyConfig_SetString(&config, &config.home, Home);
	if (PyStatus_Exception(status))
	{
		PyConfig_Clear(&config);
		ErrorLog("Python Interpreter: failed to set PYTHONHOME");
		return false;
	}

	status = Py_InitializeFromConfig(&config);
	if (PyStatus_Exception(status))
	{
		std::string msg = "Python Interpreter: Py_InitializeFromConfig failed";
		if (status.err_msg != nullptr)
			msg += std::string(": ") + status.err_msg;
		if (status.func != nullptr)
			msg += std::string(" (in ") + status.func + ")";
		PyConfig_Clear(&config);
		ErrorLog(msg);
		return false;
	}
	PyConfig_Clear(&config);
	return true;
}
} // namespace

void render_task::run()
{

	// convert provided input to a python dictionary
	auto *input = input_dictionary(*m_input);
	if (input == nullptr)
	{
		cancel();
		return;
	}
	m_input = nullptr;

	// call the renderer. the current abstractscreenrenderer gives the image itself, an older one, or a screen with a render() of its
	// own, the bytes
	auto *output{PyObject_CallMethod(m_renderer, PyObject_HasAttrString(m_renderer, "render_image") != 0 ? "render_image" : "render", "O", input)};
	Py_DECREF(input);

	if (output != nullptr)
	{
		auto *outputWidth = PyObject_CallMethod(m_renderer, "get_width", nullptr);
		auto *outputHeight = PyObject_CallMethod(m_renderer, "get_height", nullptr);

		if (outputWidth != nullptr && outputHeight != nullptr && m_target != nullptr)
		{
			const auto screenWidth = static_cast<int>(PyLong_AsLong(outputWidth));
			const auto screenHeight = static_cast<int>(PyLong_AsLong(outputHeight));

			take_output(m_renderer, output, *m_target, screenWidth, screenHeight);
		}

		if (outputHeight != nullptr)
			Py_DECREF(outputHeight);
		if (outputWidth != nullptr)
			Py_DECREF(outputWidth);

		Py_DECREF(output);
	}
	else if (PyErr_Occurred() != nullptr)
	{
		// the script failed. its error is left for the worker to log: python called again with it pending would put an error of the
		// call over it
		return;
	}

	// get commands from renderer
	auto *commandsPO = PyObject_CallMethod(m_renderer, "getCommands", nullptr);
	if (commandsPO != nullptr)
	{
		std::vector<std::string> const commands = python_external_utils::PyObjectToStringArray(commandsPO);

		Py_DECREF(commandsPO);
		for (const auto &cmd : commands)
		{
			queue_command(cmd);
		}
	}
}

bool render_task::has_image() const
{
	return m_target && m_target->shared_tex && python_image::IsImage(m_target->width, m_target->height, m_target->image.size());
}

bool render_task::has_new_image() const
{
	return has_image() && m_target->sentSerial != m_target->imageSerial;
}

void render_task::upload() const
{
	if (Global.python_uploadmain && has_image() && (has_new_image() || m_target->sentTexture != m_target->shared_tex->get_id()))
	{
		m_target->sentSerial = m_target->imageSerial.load();
		m_target->shared_tex->update_from_memory(m_target->width, m_target->height, reinterpret_cast<const uint8_t *>(m_target->image.data()));
		m_target->sentTexture = m_target->shared_tex->get_id();
	}
}

void render_task::upload_from_thread()
{
	if (Global.python_uploadmain && has_new_image())
	{
		m_target->sentSerial = m_target->imageSerial.load();
		m_uploadedbyworker = true;
		m_target->shared_tex->upload_from_thread(m_target->width, m_target->height, reinterpret_cast<const uint8_t *>(m_target->image.data()));
	}
}

bool render_task::finish_upload() const
{
	if (false == Global.python_uploadmain || nullptr == m_target || nullptr == m_target->shared_tex)
		return true;
	// the old texture is deleted and the new name published under the lock the windows of python.displaywindows bind under,
	// so none of them binds the old name once it is gone: a name bound before stays alive in its context while bound there
	std::scoped_lock lock(m_target->mutex);
	if (m_uploadedbyworker)
	{
		if (false == m_target->shared_tex->commit_thread_upload())
			return false;
		// the texture put in place has the image: it isn't sent to it again
		m_target->sentTexture = m_target->shared_tex->get_id();
	}
	else if (has_image())
	{
		upload();
	}
	else
	{
		// the script of the screen failed before it drew anything: the texture stays as it was made
		return true;
	}
	m_target->texture_id = m_target->shared_tex->get_id();
	return true;
}

void render_task::cancel() const { /* nothing to do */ }

namespace
{

// the folder of the python which goes with this build of the game
wchar_t const *python_home()
{
#ifdef _WIN32
	return sizeof(void *) == 8 ? L"python64" : L"python";
#elif __linux__
	return sizeof(void *) == 8 ? L"linuxpython64" : L"linuxpython";
#elif __APPLE__
	return sizeof(void *) == 8 ? L"macpython64" : L"macpython";
#endif
}

} // namespace

// initializes the module. returns true on success
auto python_taskqueue::init() -> bool
{

	crashreport_add_info("python.threadedupload", Global.python_threadedupload ? "yes" : "no");
	crashreport_add_info("python.uploadmain", Global.python_uploadmain ? "yes" : "no");
	if (false == start_interpreter(python_home()))
	{
		return false;
	}

	if (false == add_site_packages())
	{
		ErrorLog("Python Interpreter: failed to add the site-packages folders to sys.path");
	}

	// make CWD-local packages (e.g. the asset-side "scripts" package used by
	// texture/screen renderers) importable. Embedded CPython builds sys.path
	// from PYTHONHOME only; unlike the python CLI it does not prepend the
	// working directory, and unlike Windows' getpathp.c it does not add the
	// executable's directory either, so on POSIX "from scripts import ..."
	// would otherwise fail. "." matches how the engine resolves all other
	// assets (relative to CWD). Idempotent/harmless on Windows.
	if (PyObject *syspath = PySys_GetObject("path")) // borrowed ref
	{
		PyObject *cwd = PyUnicode_FromString(".");
		if (cwd != nullptr)
		{
			PyList_Insert(syspath, 0, cwd);
			Py_DECREF(cwd);
		}
	}

	PyObject *stringiomodule{nullptr};
	PyObject *stringioclassname{nullptr};
	PyObject *stringioobject{nullptr};

	// do the setup work while we hold the lock
	m_main = PyImport_ImportModule("__main__");
	if (m_main == nullptr)
	{
		ErrorLog("Python Interpreter: __main__ module is missing");
		goto release_and_exit;
	}

	stringiomodule = PyImport_ImportModule("io");
	stringioclassname = stringiomodule != nullptr ? PyObject_GetAttrString(stringiomodule, "StringIO") : nullptr;
	stringioobject = stringioclassname != nullptr ? PyObject_CallObject(stringioclassname, nullptr) : nullptr;
	if (stringioobject != nullptr && PySys_SetObject("stderr", stringioobject) == 0)
		m_stderr = stringioobject;
	else
		m_stderr = nullptr;

	if (false == run_file("abstractscreenrenderer"))
	{
		goto release_and_exit;
	}
	// release the lock, save the state for future use
	m_mainthread = PyEval_SaveThread();

	WriteLog("Python Interpreter: setup complete");

	// init workers
	for (auto &worker : m_workers)
	{

		GLFWwindow *openglcontextwindow = nullptr;
		if (Global.python_threadedupload)
			openglcontextwindow = Application.window(-1);
		worker = std::jthread(&python_taskqueue::run, this, openglcontextwindow, std::ref(m_tasks), std::ref(m_uploadtasks), std::ref(m_condition), std::ref(m_exit));

		if (false == worker.joinable())
		{
			return false;
		}
	}

	m_initialized = true;

	return true;

release_and_exit:
	PyEval_SaveThread();
	return false;
}

// shuts down the module
void python_taskqueue::exit()
{
	if (!m_initialized)
		return;

	// let the workers know we're done with them
	m_exit = true;
	m_condition.notify_all();
	// let them free up their shit before we proceed
	m_workers = {};
	// drop any pending render/upload tasks. the workers are joined at this
	// point so the locks are strictly defensive, but they cost nothing and
	// document intent. clearing the deque also actually releases the tasks,
	// which the previous code did not do (cancel() is a no-op stub).
	{
		std::scoped_lock lock(m_tasks.mutex);
		for (auto const &task : m_tasks.data)
		{
			task->cancel();
		}
		m_tasks.data.clear();
	}
	{
		std::scoped_lock lock(m_uploadtasks.mutex);
		m_uploadtasks.data.clear();
	}
	// reclaim cached python objects while the interpreter is still alive,
	// so no Py_DECREF lands on a finalized interpreter during later teardown
	acquire_lock();
	for (auto const &[renderername, rendererobject] : m_renderers)
	{
		Py_XDECREF(rendererobject);
	}
	m_renderers.clear();
	for (auto *screenglobals : m_screenglobals)
	{
		Py_XDECREF(screenglobals);
	}
	m_screenglobals.clear();
	Py_XDECREF(m_screenbuiltins);
	m_screenbuiltins = nullptr;
	Py_XDECREF(m_stderr);
	m_stderr = nullptr;
	Py_XDECREF(m_main);
	m_main = nullptr;
	// take a bow
	Py_Finalize();
	m_initialized = false;
}

// adds specified task along with provided collection of data to the work queue. returns true on success
auto python_taskqueue::insert(task_request const &Task) -> bool
{

	if (!m_initialized || false == Global.python_enabled || Task.renderer.empty() || Task.input == nullptr || Task.target == nullptr)
	{
		return false;
	}

	// the renderer is found by the worker (fetch_renderer()): the script of one asked for the first time runs with the gil, which
	// the drawing thread would wait for as long as the worker renders
	auto newtask = std::make_shared<render_task>(Task.renderer, Task.input, Task.target);
	bool newtaskinserted{false};
	// acquire a lock on the task queue and add the new task
	{
		std::scoped_lock lock(m_tasks.mutex);
		// check the task list for a pending request with the same target
		for (auto &task : m_tasks.data)
		{
			if (task->target() == Task.target)
			{
				// replace pending task in the slot with the more recent one
				task->cancel();
				task = newtask;
				newtaskinserted = true;
				break;
			}
		}
		if (false == newtaskinserted)
		{
			m_tasks.data.emplace_back(newtask);
		}
	}
	// potentially wake a worker to handle the new task
	m_condition.notify_one();
	// all done
	return true;
}

// executes python script stored in specified file. returns true on success
auto python_taskqueue::run_file(std::string const &File, std::string const &Path) -> bool
{

	auto const [filename, input]{read_script(File, Path)};
	if (filename.empty())
	{
		return false;
	}

	if (PyRun_SimpleString(input.c_str()) != 0)
	{
		error();
		return false;
	}

	return true;
}

// runs the script of a screen in globals of its own, which start as a copy of those of abstractscreenrenderer. returns them
// (a new reference), nullptr on failure
auto python_taskqueue::run_screen_file(std::string_view File, std::string_view Path) -> PyObject *
{
	auto const [filename, input]{read_script(File, Path)};
	if (filename.empty())
	{
		return nullptr;
	}
	// each screen runs in globals of its own, so that one doesn't change the names another (or abstractscreenrenderer) uses
	if (m_screenbuiltins == nullptr)
	{
		m_screenbuiltins = screen_builtins();
	}
	if (m_screenbuiltins == nullptr)
	{
		error();
		return nullptr;
	}
	// the names of abstractscreenrenderer are copied, not left to the builtins: a screen checks globals() for its class
	auto *screenglobals{PyDict_Copy(PyModule_GetDict(m_main))};
	if (screenglobals == nullptr)
	{
		error();
		return nullptr;
	}
	auto *result{
		PyDict_SetItemString(screenglobals, "__builtins__", m_screenbuiltins) != 0 ?
			nullptr :
			PyRun_String(input.c_str(), Py_file_input, screenglobals, screenglobals) };
	if (result == nullptr)
	{
		Py_DECREF(screenglobals);
		error();
		return nullptr;
	}
	Py_DECREF(result);
	share_screen_names(screenglobals, PyModule_GetDict(m_main), m_screenbuiltins);
	return screenglobals;
}

// acquires the python gil and sets the main thread as current
void python_taskqueue::acquire_lock()
{

	PyEval_RestoreThread(m_mainthread);
}

// releases the python gil and swaps the main thread out
void python_taskqueue::release_lock() const
{

	PyEval_SaveThread();
}

auto python_taskqueue::fetch_renderer(std::string const &Renderer) -> PyObject *
{

	if (auto const lookup{m_renderers.find(Renderer)}; lookup != std::end(m_renderers))
	{
		return lookup->second;
	}
	// try to load specified renderer class
	std::string const path{substr_path(Renderer)};
	auto const file{Renderer.substr(path.size())};
	PyObject *renderer{nullptr};
	PyObject *rendererarguments{nullptr};
	PyObject *renderername{nullptr};
	PyObject *screenglobals{nullptr};
	{
		if (m_main == nullptr)
		{
			ErrorLog("Python Renderer: __main__ module is missing");
			goto cache_and_return;
		}

		screenglobals = run_screen_file(file, path);
		if (screenglobals == nullptr)
		{
			goto cache_and_return;
		}
		m_screenglobals.emplace_back(screenglobals);
		renderername = PyDict_GetItemString(screenglobals, file.c_str()); // borrowed
		if (renderername == nullptr)
		{
			// a class of that name defined by a screen loaded before, as __main__ had it
			renderername = PyDict_GetItemString(m_screenbuiltins, file.c_str()); // borrowed
		}
		if (renderername == nullptr)
		{
			ErrorLog("Python Renderer: class \"" + file + "\" not defined");
			goto cache_and_return;
		}
		rendererarguments = Py_BuildValue("(s)", path.c_str());
		if (rendererarguments == nullptr)
		{
			ErrorLog("Python Renderer: failed to create initialization arguments");
			goto cache_and_return;
		}
		renderer = PyObject_CallObject(renderername, rendererarguments);
		if (renderer != nullptr)
		{
			auto *formatresult{PyObject_CallMethod(renderer, "manul_set_format", "(s)", "RGBA")};
			Py_XDECREF(formatresult);
		}

		if (PyErr_Occurred() != nullptr)
		{
			error();
			Py_XDECREF(renderer);
			renderer = nullptr;
		}

	cache_and_return:
		// clean up after yourself
		if (rendererarguments != nullptr)
		{
			Py_DECREF(rendererarguments);
		}
	}
	// cache the failures as well so we don't try again on subsequent requests. the screen script run above may let go of the gil:
	// with one worker (WORKERCOUNT) nothing else loads a class meanwhile; with more, two could load the same one, and the one which
	// comes second here would be left out of the cache without its reference given back
	m_renderers.try_emplace(Renderer, renderer);
	return renderer;
}

void python_taskqueue::executeTask(std::shared_ptr<render_task> const &Task, bool const Uploads, uploadtask_sequence &Upload_Tasks)
{
	// without a renderer (its script failed) the task is dropped
	if (false == Task->use_renderer(fetch_renderer(Task->renderer_name())))
	{
		return;
	}
	// execute python code
	Task->run();
	if (Uploads)
	{
		Task->upload_from_thread();
	}
	{
		// the drawing thread uploads the image, or puts in place the one uploaded here
		std::scoped_lock lock(Upload_Tasks.mutex);
		Upload_Tasks.data.push_back(Task);
	}
	if (PyErr_Occurred() != nullptr)
		error();
}

void python_taskqueue::run(GLFWwindow *Context, rendertask_sequence &Tasks, uploadtask_sequence &Upload_Tasks, threading::condition_variable &Condition, std::atomic<bool> const &Exit)
{

	if (Context)
		glfwMakeContextCurrent(Context);

	// create a state object for this thread
	PyEval_AcquireThread(m_mainthread);
	auto *threadstate{PyThreadState_New(m_mainthread->interp)};
	PyEval_ReleaseThread(m_mainthread);

	std::shared_ptr<render_task> task{nullptr};

	while (false == Exit.load())
	{
		// regardless of the reason we woke up prime the spurious wakeup flag for the next time
		Condition.spurious(true);
		// keep working as long as there's any scheduled tasks
		do
		{
			task = nullptr;
			// acquire a lock on the task queue and potentially grab a task from it
			{
				std::scoped_lock lock(Tasks.mutex);
				if (false == Tasks.data.empty())
				{
					// fifo
					task = Tasks.data.front();
					Tasks.data.pop_front();
				}
			}
			if (task != nullptr)
			{
				// swap in my thread state
				PyEval_RestoreThread(threadstate);
				executeTask(task, Context != nullptr, Upload_Tasks);
				// clear the thread state
				PyEval_SaveThread();
			}
			// TBD, TODO: add some idle time between tasks in case we're on a single thread cpu?
		} while (task != nullptr);
		// if there's nothing left to do wait until there is
		// short timeout: notify_all() in exit() can race with the worker's
		// transition into the wait, and the run loop also drives prompt
		// shutdown checks
		Condition.wait_for(std::chrono::milliseconds(250));
	}
	// clean up thread state data
	// Re-acquire the GIL with this worker's thread state, then clear and delete it.
	// PyThreadState_DeleteCurrent() frees the current thread state AND releases the GIL,
	// so we must NOT call PyEval_SaveThread() afterwards: at that point the current
	// thread state is already NULL and PyEval_SaveThread() fatals on a NULL tstate.
	PyEval_RestoreThread(threadstate);
	PyThreadState_Clear(threadstate);
	PyThreadState_DeleteCurrent();

	// detach the GL context before the worker terminates; some drivers
	// (NVIDIA on X11, certain Mesa/Wayland configs) hang in process teardown
	// if a context is still current on a dying thread
	if (Context)
		glfwMakeContextCurrent(nullptr);
}

void python_taskqueue::update()
{
	{
		// the commands of the screens go to the train driven now
		std::vector<PendingCommand> commands;
		{
			std::scoped_lock lock(pendingCommandsMutex());
			commands.swap(pendingCommands());
		}
		for (auto const &command : commands)
		{
			if (simulation::Train == nullptr)
				continue;
			WriteLog(std::format("Python: Executing command [{}] with params: P1={} P2={} Target ID={}", command.name, static_cast<int>(command.data.param1), static_cast<int>(command.data.param2), simulation::Train->id()));
			simulation::Commands.push(command.data, static_cast<size_t>(command_target::vehicle) | simulation::Train->id());
		}
	}
	std::scoped_lock lock(m_uploadtasks.mutex);

	// a task whose image a worker uploaded stays until the gpu has the image
	std::erase_if(m_uploadtasks.data, [](std::shared_ptr<render_task> const &Task) { return Task->finish_upload(); });
}

namespace
{
// the text of the object into the error log; false if it has none
bool logObjectText(PyObject *Object)
{
	auto *text{PyObject_Str(Object)};
	if (text == nullptr)
		return false;
	if (const char *s = PyUnicode_AsUTF8(text); s)
		ErrorLog(s);
	Py_DECREF(text);
	return true;
}

// the error python wrote to its buffered stderr
void logBufferedError(PyObject *Stderr)
{
	// std err pythona jest buforowane
	PyErr_Print();
	if (auto *errortext{PyObject_CallMethod(Stderr, "getvalue", nullptr)}; errortext != nullptr)
	{
		if (const char *errstr = PyUnicode_AsUTF8(errortext); errstr != nullptr)
			ErrorLog(errstr);
		Py_DECREF(errortext);
	}
	Py_XDECREF(PyObject_CallMethod(Stderr, "truncate", "L", (long long)0));
	Py_XDECREF(PyObject_CallMethod(Stderr, "seek", "L", (long long)0));
}

// the error python raised, the type, the value and the traceback of it
void logFetchedError()
{
	// nie dziala bufor pythona
	PyObject *type;
	PyObject *value;
	PyObject *traceback;
	PyErr_Fetch(&type, &value, &traceback);
	if (type == nullptr)
	{
		ErrorLog("Python Interpreter: don't know how to handle null exception");
	}
	PyErr_NormalizeException(&type, &value, &traceback);
	if (type == nullptr)
	{
		ErrorLog("Python Interpreter: don't know how to handle null exception");
	}
	logObjectText(type);
	if (value != nullptr)
	{
		logObjectText(value);
	}
	if (false == logObjectText(traceback))
	{
		WriteLog("Python Interpreter: failed to retrieve the stack traceback");
	}
	// PyErr_Fetch() gave them to us; the traceback holds the frames of the script with all their variables
	Py_XDECREF(type);
	Py_XDECREF(value);
	Py_XDECREF(traceback);
}
} // namespace

void python_taskqueue::error()
{
	if (m_stderr != nullptr)
	{
		logBufferedError(m_stderr);
	}
	else
	{
		logFetchedError();
	}
}

std::vector<std::string> python_external_utils::PyObjectToStringArray(PyObject *pyList)
{
	std::vector<std::string> result;
	std::vector<std::string> emptyIfError = {};
	if (!PySequence_Check(pyList))
	{
		ErrorLog("Python: Failed to convert PyObject -> vector<string>");
		return emptyIfError;
	}

	Py_ssize_t size = PySequence_Size(pyList);
	for (Py_ssize_t i = 0; i < size; ++i)
	{
		PyObject *item = PySequence_GetItem(pyList, i); // Increments reference count
		if (item == nullptr)
		{
			ErrorLog("Python: Failed to get item from sequence.");
			return emptyIfError;
		}

		const char *str = PyUnicode_AsUTF8(item);
		if (str == nullptr)
		{
			Py_DECREF(item);
			ErrorLog("Python: Failed to convert item to string.");
			return emptyIfError;
		}

		result.emplace_back(str);
		Py_DECREF(item); // Decrease reference count for the item
	}

	return result;
}

#ifdef __GNUC__
#pragma GCC diagnostic pop
#endif
