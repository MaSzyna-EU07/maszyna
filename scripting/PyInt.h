/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#ifdef _POSIX_C_SOURCE
#undef _POSIX_C_SOURCE
#endif

#ifdef _XOPEN_SOURCE
#undef _XOPEN_SOURCE
#endif

#ifdef _MSC_VER
#pragma warning(push)
#pragma warning(disable : 5033)
#endif
#ifdef __GNUC__
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wregister"
#endif

#include "utilities/stringhash.h"

#ifdef WITH_PYTHON
#ifdef _DEBUG
#undef _DEBUG // bez tego macra Py_DECREF powoduja problemy przy linkowaniu
#include "Python.h"
#define _DEBUG
#else
#include "Python.h"
#endif
#else
#define PyObject void
#define PyThreadState void
#endif

#ifdef __GNUC__
#pragma GCC diagnostic pop
#endif
#ifdef _MSC_VER
#pragma warning(pop)
#endif

#include "utilities/Classes.h"
#include "utilities/utilities.h"
#include "model/Texture.h"
#include <atomic>
#include <cstdint>
#include <string_view>
#include <thread>
#include <vector>

#define PyGetFloat(param) PyFloat_FromDouble(param)
#define PyGetBool(param) param ? Py_True : Py_False

// python rendertarget
struct python_rt
{
	std::mutex mutex;

	ITexture *shared_tex;
	// keeps the texture made for as long as a screen shows it or a task draws into it (ITexture::keep()); none for a texture the owner
	// of the target keeps itself
	std::shared_ptr<void> kept_texture;

	int format;
	int components;
	int width;
	int height;
	std::string image;
	// the number of the image, a new one each time it differs from the one before, and of the one sent to the texture: most screens draw
	// the same image over and over, and it goes to the card once
	std::atomic<std::uint64_t> imageSerial{0};
	std::atomic<std::uint64_t> sentSerial{0};
	// the name of the texture the drawing thread sent the image to. the texture read from its file after that has another one, without
	// the image, which is sent again then
	std::size_t sentTexture{0};
	// gl name of the texture with the last image put in place, for the windows of python.displaywindows (0: none yet). the image
	// uploaded by a worker gets a texture of its own, so the name changes with each one
	size_t texture_id{0};

	std::chrono::high_resolution_clock::time_point timestamp;
};

// TODO: extract common base and inherit specialization from it
class render_task
{

  public:
	// constructors
	render_task(std::string_view Renderer, std::shared_ptr<dictionary_source> Input, std::shared_ptr<python_rt> Target) : m_renderername(Renderer), m_input(Input), m_target(Target) {}
	// methods
	auto renderer_name() const -> std::string const &
	{
		return m_renderername;
	}
	// the renderer of the task, found by the worker before run(). returns: whether there is one
	auto use_renderer(PyObject *Renderer) -> bool
	{
		m_renderer = Renderer;
		return m_renderer != nullptr;
	}
	void run();
	// uploads the image on the drawing thread
	void upload() const;
	// uploads the image on a worker with a gl context of its own (python.threadedupload); finish_upload() puts it in place
	void upload_from_thread();
	// on the drawing thread: uploads the image, or puts in place the one a worker uploaded. false while the gpu hasn't got
	// the latter yet, to be called again
	bool finish_upload() const;
	void cancel() const;
	auto target() const -> std::shared_ptr<python_rt>
	{
		return m_target;
	}

  private:
	// methods
	// whether the target has a texture and an image for it, of this task or of one before
	bool has_image() const;
	// whether the image differs from the one the texture has
	bool has_new_image() const;
	// members
	std::string m_renderername;
	PyObject *m_renderer{nullptr};
	std::shared_ptr<dictionary_source> m_input{nullptr};
	std::shared_ptr<python_rt> m_target{nullptr};
	// set by upload_from_thread(); read by the drawing thread after the task was handed over under the lock of the queue
	bool m_uploadedbyworker{false};
};

class python_taskqueue
{

  public:
	// types
	struct task_request
	{

		std::string const &renderer;
		std::shared_ptr<dictionary_source> input;
		std::shared_ptr<python_rt> target;
	};
	// constructors
	python_taskqueue() = default;
	// methods
	// initializes the module. returns true on success
	auto init() -> bool;
	// shuts down the module
	void exit();
	// adds specified task along with provided collection of data to the work queue. returns true on success
	auto insert(task_request const &Task) -> bool;
	// executes python script stored in specified file. returns true on success
	auto run_file(std::string const &File, std::string const &Path = "") -> bool;
	// acquires the python gil and sets the main thread as current
	void acquire_lock();
	// releases the python gil and swaps the main thread out
	void release_lock() const;

	void update();

  private:
	// types
	static int const WORKERCOUNT{1};
	using worker_array = std::array<std::jthread, WORKERCOUNT>;
	using rendertask_sequence = threading::lockable<std::deque<std::shared_ptr<render_task>>>;
	using uploadtask_sequence = threading::lockable<std::deque<std::shared_ptr<render_task>>>;
	// methods
	// the renderer of that name, loaded the first time it's asked for. called by a worker, which holds the gil
	auto fetch_renderer(std::string const &Renderer) -> PyObject *;
	// runs the script of a screen in globals of its own, which start as a copy of those of abstractscreenrenderer. returns
	// them (a new reference), nullptr on failure
	auto run_screen_file(std::string_view File, std::string_view Path) -> PyObject *;
	void run(GLFWwindow *Context, rendertask_sequence &Tasks, uploadtask_sequence &Upload_Tasks, threading::condition_variable &Condition, std::atomic<bool> const &Exit);
	void error();
	// a task taken from the queue run with the gil held: its python code, the image uploaded by the worker with a context of its
	// own (Uploads), then handed to the drawing thread; dropped without a renderer (its script failed)
	void executeTask(std::shared_ptr<render_task> const &Task, bool const Uploads, uploadtask_sequence &Upload_Tasks);

	// members
	PyObject *m_main{nullptr};
	// the builtins of the screens: python's own, and the names defined by the screens loaded so far, the last one's when
	// several define a name. a screen finds there a name it reads but doesn't define itself, as it did when all the screens
	// ran in __main__ and one could rebind the names of another. python's own builtins are not overwritten by them. a name is
	// shared by reference as it is once its screen has loaded: a screen rebinding it later (global in a method) changes it
	// for itself only, while a change to a shared object (a dict, a list) is seen by all. made with the first screen
	PyObject *m_screenbuiltins{nullptr};
	std::vector<PyObject *> m_screenglobals; // the globals of each screen file, kept as long as its classes are
	PyObject *m_stderr{nullptr};
	PyThreadState *m_mainthread{nullptr};
	worker_array m_workers;
	threading::condition_variable m_condition; // wakes up the workers
	std::atomic<bool> m_exit{false}; // signals the workers to quit
	std::unordered_map<std::string, PyObject *, string_hash, std::equal_to<>> m_renderers; // cache of python classes, used by the workers with the gil
	rendertask_sequence m_tasks;
	uploadtask_sequence m_uploadtasks;
	bool m_initialized{false};
};

class python_external_utils
{
  public:
	static std::vector<std::string> PyObjectToStringArray(PyObject *pyList);
};
