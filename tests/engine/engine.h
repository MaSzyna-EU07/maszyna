#pragma once

#include <string>
#include <string_view>
#include <vector>

namespace test {

// what the code under test asked of the engine and wrote to the log, in the order it did
std::vector<std::string> &journal();
void note(std::string Line);
// the lines of the journal as text; the journal is empty then
std::string takeJournal();
// the same with the lines put in order, where the order the code goes in is that of an unordered container. with the texts dumped
// (dumping()) they stay as they came, as two builds of one compiler go in the same order
std::string takeSortedJournal();

// the clocks of the game
struct Clock
{
	double frame{0.0}; // the time of the simulation since the last frame, seconds
	double drawn{0.0}; // the time since the last frame drawn
	double now{0.0}; // the time of the simulation
	double drawnnow{0.0}; // the time of the frames drawn
};
Clock &clock();

// the settings of the user are looked for in a folder of this run, never in those of the one who runs the tests
class Profile
{
  public:
	Profile();
	~Profile();
	Profile(Profile const &) = delete;
	Profile &operator=(Profile const &) = delete;

  private:
	std::string m_folder;
};

// a file of settings of the user, there as long as the object is
class UserFile
{
  public:
	UserFile(std::string_view Name, std::string_view Text);
	~UserFile();
	UserFile(UserFile const &) = delete;
	UserFile &operator=(UserFile const &) = delete;

  private:
	std::string m_path;
};

} // namespace test
