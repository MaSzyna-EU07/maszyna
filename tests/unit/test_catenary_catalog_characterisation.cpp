#include "stdafx.h"
#include "doctest.h"

#include <format>
#include <sstream>
#include <string>
#include <vector>

#include "world/catenary_catalog.h"
#include "world/catenary_cantilever.h"

// what structure_catalog::parse makes of a data file (data/traction_catalog.txt) and which card pick_card takes from it:
// every keyword of every entry, every error, and the choice of a card for every way a group, a family, a card, an
// execution and a reach can meet. Both are compared as text, so that the two can be restructured without changing them

namespace {

std::vector<std::string> lines(std::string const &Text) {
	std::vector<std::string> result;
	std::istringstream stream{Text};
	for (std::string line; std::getline(stream, line);) {
		result.push_back(line);
	}
	return result;
}

template <typename Range> std::string joined(Range const &Values) {
	std::string text;
	for (auto const &value : Values) {
		text += (text.empty() ? "" : " ") + std::format("{}", value);
	}
	return text;
}

std::string dump(catenary::structure_catalog const &Catalog, std::vector<std::string> const &Errors) {
	auto text{std::format("empty={}\n", Catalog.empty())};
	for (auto const &category : Catalog.categories()) {
		text += std::format("category [{}] title=[{}] text=[{}]\n", category.id, category.title, category.text);
	}
	for (auto const &group : Catalog.groups()) {
		text += std::format("group [{}] category=[{}] title=[{}] text=[{}] execution_user={}\n", group.id, group.category, group.title, group.text, group.execution_user);
		for (auto const &[number, title] : group.executions) {
			text += std::format("  exec {} [{}]\n", number, title);
		}
	}
	for (auto const &family : Catalog.families()) {
		text += std::format("family [{}] group=[{}] title=[{}] text=[{}] image=[{}] cards=[{}] curve={} toward={}\n", family.id, family.group, family.title, family.text, family.image,
		                    joined(family.cards), family.curve, family.toward);
	}
	for (auto const &polegroup : Catalog.polegroups()) {
		text += std::format("polegroup [{}] title=[{}] text=[{}] foundation=[{}] site=[{}] no_switch={} poles=[{}]\n", polegroup.id, polegroup.title, polegroup.text, polegroup.foundation,
		                    polegroup.site, polegroup.no_switch, joined(polegroup.poles));
	}
	for (auto const &error : Errors) {
		text += "error " + error + "\n";
	}
	return text;
}

std::string parsed(std::vector<std::string> const &Texts) {
	catenary::structure_catalog catalog;
	std::vector<std::string> errors;
	auto number{0};
	for (auto const &text : Texts) {
		catalog.parse(lines(text), std::format("file{}.txt", ++number), errors);
	}
	return dump(catalog, errors);
}

std::string const entries{
    "// a comment alone\n"
    "\n"
    "   \t  \n"
    "\v\n"
    "text before anything\n"
    "exec 1 : before any group\n"
    "category\n"
    "category main : The main ones // with a comment after\n"
    "text first words\n"
    "   text    second words   \n"
    "text\n"
    "exec 2 : after a category\n"
    "category bare\n"
    "category spaced   :    A title with  two spaces   \n"
    "category nocolon: a colon without the space before it\n"
    "group\n"
    "group alone\n"
    "group tubes main : Tubes\n"
    "text of the tubes\n"
    "exec 1 : pushed\n"
    "exec 2\n"
    "exec\n"
    "exec x : not a number\n"
    "exec 12abc : a number with a tail\n"
    "exec -3 : below zero\n"
    "group tees main execution reach : Tees\n"
    "group users main execution user more : Users\n"
    "group odd main colour red execution reach left : Odd words\n"
    "group lost nowhere : In a category which isn't there\n"
    "text of the lost group\n"
    "textual lines are no text\n"
    "family\n"
    "family alone\n"
    "family straight tubes cards 1110-1112 0111 curve no toward yes image textures/a.png : Straight\n"
    "text of the family\n"
    "exec 7 : after a family, for the last group\n"
    "family curved tubes curve yes toward no cards 1120 1121 : Curved\n"
    "family bycard tubes cards 1131 1132 toward card\n"
    "family nocards tubes curve yes\n"
    "text after a family which wasn't taken\n"
    "family badrange tubes cards 5-1\n"
    "family wide tubes cards 1-200\n"
    "family badnumber tubes cards 1-x 2 3 image later\n"
    "family tail tubes cards 1x 7y-9z\n"
    "family unknown tubes cards 1 colour red\n"
    "family curvelast tubes cards 1 curve\n"
    "family towardlast tubes cards 1 toward\n"
    "family imagelast tubes cards 1 image\n"
    "family nogroup nowhere cards 4 : In a group which isn't there\n"
    "family twice tubes cards 1 2 cards 3 curve yes curve no\n"
    "polegroup\n"
    "polegroup lattice foundation piles site line no_switch poles 1611 1612 site 1613 : Lattice\n"
    "text of the poles\n"
    "exec 3 : after a polegroup\n"
    "polegroup bare\n"
    "polegroup odd colour red poles 1 2\n"
    "polegroup last foundation\n"
    "polegroup lastsite poles\n"
    "nothing here\n"
    "text after a keyword which isn't known\n"
    "single\n"};

std::string const second{
    "text at the start of the second file\n"
    "group more main : More\n"
    "exec 4 : in the second file\n"
    "category late : Late\n"
    "exec 5 : after a category again\n"};

// the cantilevers the cards of the catalogue below stand for: card, execution and the band of the reach
std::string const schemes{
    "assembly A point a wire endassembly "
    "scheme 1110 1 reach 1.45 1.75 assembly A endscheme scheme 1110 2 reach 1.45 1.75 assembly A endscheme "
    "scheme 1111 1 reach 1.75 2.05 assembly A endscheme scheme 1112 2 reach 2.05 2.35 assembly A endscheme "
    "scheme 1120 1 reach 1.45 1.75 assembly A endscheme scheme 1121 1 reach 1.75 2.05 assembly A endscheme "
    "scheme 1131 1 reach 1.45 2.0 assembly A endscheme scheme 1131 2 reach 1.45 2.0 assembly A endscheme "
    "scheme 1132 1 reach 1.45 2.0 assembly A endscheme "
    "scheme 2001 3 reach 1.0 2.0 assembly A endscheme scheme 2002 1 reach 2.0 3.0 assembly A endscheme "
    "scheme 1150 1 reach 4.7 4.7 assembly A endscheme "};

std::string const catalogue{
    "category c : Cantilevers\n"
    "group g1 c : By the user\n"
    "group g2 c execution reach : By the reach\n"
    "group g3 c : With no families\n"
    "family f1 g1 cards 1110-1112 curve no toward yes\n"
    "family f2 g1 cards 1120 1121 curve yes toward no\n"
    "family f3 g1 cards 1131 1132 toward card\n"
    "family f4 g2 cards 2001 2002\n"
    "family f5 g1 cards 1150 1199\n"};

struct Pick {
	std::string group;
	std::string family;
	int card;
	bool curve;
	bool toward;
	int execution;
	double reach;
};

std::string picked(std::vector<Pick> const &Picks) {
	catenary::structure_catalog catalog;
	catenary::cantilever_catalog cantilevers;
	std::vector<std::string> errors;
	catalog.parse(lines(catalogue), "catalogue", errors);
	std::vector<std::string> tokens;
	std::istringstream stream{schemes};
	for (std::string word; stream >> word;) {
		tokens.push_back(word);
	}
	cantilevers.parse(tokens, "schemes", errors);
	auto text{std::format("errors={}\n", errors.size())};
	for (auto const &pick : Picks) {
		auto const result{catenary::pick_card(catalog, cantilevers, {pick.group, pick.family, pick.card, pick.curve, pick.toward, pick.execution, pick.reach})};
		text += std::format("[{}] [{}] card={} curve={} toward={} execution={} reach={} -> family=[{}] scheme=[{}] execution_changed={} problem=[{}]\n", pick.group, pick.family, pick.card,
		                    pick.curve, pick.toward, pick.execution, pick.reach, (result.family != nullptr ? result.family->id : "-"),
		                    (result.scheme != nullptr ? std::format("{}-{}", result.scheme->card, result.scheme->execution) : "-"), result.execution_changed, result.problem);
	}
	return text;
}

// what the catalogue made of the texts above before it was restructured
std::string const expectedEntries{R"==(empty=false
category [main] title=[The main ones] text=[first words second words ]
category [bare] title=[] text=[]
category [spaced] title=[A title with  two spaces] text=[]
category [nocolon:] title=[] text=[]
group [tubes] category=[main] title=[Tubes] text=[of the tubes] execution_user=true
  exec 1 [pushed]
  exec 2 []
  exec 12 [a number with a tail]
  exec -3 [below zero]
group [tees] category=[main] title=[Tees] text=[] execution_user=false
group [users] category=[main] title=[Users] text=[] execution_user=true
group [odd] category=[main] title=[Odd words] text=[] execution_user=false
group [lost] category=[nowhere] title=[In a category which isn't there] text=[of the lost group] execution_user=true
  exec 7 [after a family, for the last group]
family [straight] group=[tubes] title=[Straight] text=[of the family] image=[textures/a.png] cards=[1110 1111 1112 111] curve=0 toward=1
family [curved] group=[tubes] title=[Curved] text=[] image=[] cards=[1120 1121] curve=1 toward=0
family [bycard] group=[tubes] title=[] text=[] image=[] cards=[1131 1132] curve=-1 toward=2
family [tail] group=[tubes] title=[] text=[] image=[] cards=[1 7 8 9] curve=-1 toward=-1
family [nogroup] group=[nowhere] title=[In a group which isn't there] text=[] image=[] cards=[4] curve=-1 toward=-1
family [twice] group=[tubes] title=[] text=[] image=[] cards=[1 2 3] curve=0 toward=-1
polegroup [lattice] title=[Lattice] text=[of the poles] foundation=[piles] site=[line] no_switch=true poles=[1611 1612 site 1613]
polegroup [bare] title=[] text=[] foundation=[] site=[] no_switch=false poles=[]
polegroup [odd] title=[] text=[] foundation=[] site=[] no_switch=false poles=[]
polegroup [last] title=[] text=[] foundation=[] site=[] no_switch=false poles=[]
polegroup [lastsite] title=[] text=[] foundation=[] site=[] no_switch=false poles=[]
error Catenary: file "file1.txt" line 5: "text" before any entry
error Catenary: file "file1.txt" line 6: "exec" needs a number and a group before it
error Catenary: file "file1.txt" line 7: "category" without an id
error Catenary: file "file1.txt" line 12: "exec" needs a number and a group before it
error Catenary: file "file1.txt" line 16: "group" without an id
error Catenary: file "file1.txt" line 17: group "alone" needs its category
error Catenary: file "file1.txt" line 22: "exec" needs a number and a group before it
error Catenary: file "file1.txt" line 23: bad execution number
error Catenary: file "file1.txt" line 28: group "odd": unknown keyword "colour"
error Catenary: file "file1.txt" line 29: group "lost" is in category "nowhere" which isn't defined before it
error Catenary: file "file1.txt" line 31: unknown keyword "textual"
error Catenary: file "file1.txt" line 32: "family" without an id
error Catenary: file "file1.txt" line 33: family "alone" needs its group
error Catenary: file "file1.txt" line 39: family "nocards" has no cards
error Catenary: file "file1.txt" line 40: "text" before any entry
error Catenary: file "file1.txt" line 41: family "badrange": bad card "5-1"
error Catenary: file "file1.txt" line 42: family "wide": bad card "1-200"
error Catenary: file "file1.txt" line 43: family "badnumber": bad card "1-x"
error Catenary: file "file1.txt" line 45: family "unknown": unknown keyword "colour"
error Catenary: file "file1.txt" line 46: family "curvelast": unknown keyword "curve"
error Catenary: file "file1.txt" line 47: family "towardlast": unknown keyword "toward"
error Catenary: file "file1.txt" line 48: family "imagelast": unknown keyword "image"
error Catenary: file "file1.txt" line 49: family "nogroup" is in group "nowhere" which isn't defined before it
error Catenary: file "file1.txt" line 51: "polegroup" without an id
error Catenary: file "file1.txt" line 54: "exec" needs a number and a group before it
error Catenary: file "file1.txt" line 56: polegroup "odd": unknown keyword "colour"
error Catenary: file "file1.txt" line 57: polegroup "last": unknown keyword "foundation"
error Catenary: file "file1.txt" line 59: unknown keyword "nothing"
error Catenary: file "file1.txt" line 60: "text" before any entry
error Catenary: file "file1.txt" line 61: "single" without an id
)=="};
std::string const expectedSecond{R"==(empty=false
category [main] title=[The main ones] text=[first words second words ]
category [bare] title=[] text=[]
category [spaced] title=[A title with  two spaces] text=[]
category [nocolon:] title=[] text=[]
category [late] title=[Late] text=[]
group [tubes] category=[main] title=[Tubes] text=[of the tubes] execution_user=true
  exec 1 [pushed]
  exec 2 []
  exec 12 [a number with a tail]
  exec -3 [below zero]
group [tees] category=[main] title=[Tees] text=[] execution_user=false
group [users] category=[main] title=[Users] text=[] execution_user=true
group [odd] category=[main] title=[Odd words] text=[] execution_user=false
group [lost] category=[nowhere] title=[In a category which isn't there] text=[of the lost group] execution_user=true
  exec 7 [after a family, for the last group]
group [more] category=[main] title=[More] text=[] execution_user=true
  exec 4 [in the second file]
family [straight] group=[tubes] title=[Straight] text=[of the family] image=[textures/a.png] cards=[1110 1111 1112 111] curve=0 toward=1
family [curved] group=[tubes] title=[Curved] text=[] image=[] cards=[1120 1121] curve=1 toward=0
family [bycard] group=[tubes] title=[] text=[] image=[] cards=[1131 1132] curve=-1 toward=2
family [tail] group=[tubes] title=[] text=[] image=[] cards=[1 7 8 9] curve=-1 toward=-1
family [nogroup] group=[nowhere] title=[In a group which isn't there] text=[] image=[] cards=[4] curve=-1 toward=-1
family [twice] group=[tubes] title=[] text=[] image=[] cards=[1 2 3] curve=0 toward=-1
polegroup [lattice] title=[Lattice] text=[of the poles] foundation=[piles] site=[line] no_switch=true poles=[1611 1612 site 1613]
polegroup [bare] title=[] text=[] foundation=[] site=[] no_switch=false poles=[]
polegroup [odd] title=[] text=[] foundation=[] site=[] no_switch=false poles=[]
polegroup [last] title=[] text=[] foundation=[] site=[] no_switch=false poles=[]
polegroup [lastsite] title=[] text=[] foundation=[] site=[] no_switch=false poles=[]
error Catenary: file "file1.txt" line 5: "text" before any entry
error Catenary: file "file1.txt" line 6: "exec" needs a number and a group before it
error Catenary: file "file1.txt" line 7: "category" without an id
error Catenary: file "file1.txt" line 12: "exec" needs a number and a group before it
error Catenary: file "file1.txt" line 16: "group" without an id
error Catenary: file "file1.txt" line 17: group "alone" needs its category
error Catenary: file "file1.txt" line 22: "exec" needs a number and a group before it
error Catenary: file "file1.txt" line 23: bad execution number
error Catenary: file "file1.txt" line 28: group "odd": unknown keyword "colour"
error Catenary: file "file1.txt" line 29: group "lost" is in category "nowhere" which isn't defined before it
error Catenary: file "file1.txt" line 31: unknown keyword "textual"
error Catenary: file "file1.txt" line 32: "family" without an id
error Catenary: file "file1.txt" line 33: family "alone" needs its group
error Catenary: file "file1.txt" line 39: family "nocards" has no cards
error Catenary: file "file1.txt" line 40: "text" before any entry
error Catenary: file "file1.txt" line 41: family "badrange": bad card "5-1"
error Catenary: file "file1.txt" line 42: family "wide": bad card "1-200"
error Catenary: file "file1.txt" line 43: family "badnumber": bad card "1-x"
error Catenary: file "file1.txt" line 45: family "unknown": unknown keyword "colour"
error Catenary: file "file1.txt" line 46: family "curvelast": unknown keyword "curve"
error Catenary: file "file1.txt" line 47: family "towardlast": unknown keyword "toward"
error Catenary: file "file1.txt" line 48: family "imagelast": unknown keyword "image"
error Catenary: file "file1.txt" line 49: family "nogroup" is in group "nowhere" which isn't defined before it
error Catenary: file "file1.txt" line 51: "polegroup" without an id
error Catenary: file "file1.txt" line 54: "exec" needs a number and a group before it
error Catenary: file "file1.txt" line 56: polegroup "odd": unknown keyword "colour"
error Catenary: file "file1.txt" line 57: polegroup "last": unknown keyword "foundation"
error Catenary: file "file1.txt" line 59: unknown keyword "nothing"
error Catenary: file "file1.txt" line 60: "text" before any entry
error Catenary: file "file1.txt" line 61: "single" without an id
error Catenary: file "file2.txt" line 1: "text" before any entry
error Catenary: file "file2.txt" line 5: "exec" needs a number and a group before it
)=="};
std::string const expectedPicks{R"==(errors=0
[nowhere] [] card=0 curve=false toward=true execution=1 reach=1.5 -> family=[-] scheme=[-] execution_changed=false problem=[no group "nowhere" in the catalogue]
[g3] [] card=0 curve=false toward=true execution=1 reach=1.5 -> family=[-] scheme=[-] execution_changed=false problem=[no family of the group fits]
[g1] [] card=0 curve=false toward=true execution=1 reach=1.5 -> family=[f1] scheme=[1110-1] execution_changed=false problem=[]
[g1] [] card=0 curve=false toward=true execution=2 reach=1.5 -> family=[f1] scheme=[1110-2] execution_changed=false problem=[]
[g1] [] card=0 curve=false toward=true execution=3 reach=1.5 -> family=[f1] scheme=[1110-1] execution_changed=true problem=[]
[g1] [] card=0 curve=false toward=true execution=2 reach=2.1 -> family=[f1] scheme=[1112-2] execution_changed=false problem=[]
[g1] [] card=0 curve=false toward=true execution=1 reach=2.1 -> family=[f1] scheme=[1112-2] execution_changed=true problem=[]
[g1] [] card=0 curve=false toward=true execution=2 reach=1.9 -> family=[f3] scheme=[1131-2] execution_changed=false problem=[]
[g1] [] card=0 curve=false toward=true execution=1 reach=1.75 -> family=[f1] scheme=[1111-1] execution_changed=false problem=[]
[g1] [] card=0 curve=false toward=true execution=1 reach=1.45 -> family=[f1] scheme=[1110-1] execution_changed=false problem=[]
[g1] [] card=0 curve=false toward=true execution=1 reach=1.44 -> family=[-] scheme=[-] execution_changed=false problem=[no card of the group covers A = 1.44 m on a straight, wires towards the pole]
[g1] [] card=0 curve=false toward=true execution=1 reach=2.35 -> family=[-] scheme=[-] execution_changed=false problem=[no card of the group covers A = 2.35 m on a straight, wires towards the pole]
[g1] [] card=0 curve=true toward=false execution=1 reach=1.5 -> family=[f2] scheme=[1120-1] execution_changed=false problem=[]
[g1] [] card=0 curve=true toward=false execution=1 reach=1.9 -> family=[f2] scheme=[1121-1] execution_changed=false problem=[]
[g1] [] card=0 curve=true toward=false execution=1 reach=2.2 -> family=[-] scheme=[-] execution_changed=false problem=[no card of the group covers A = 2.20 m on a curve, wires away from the pole]
[g1] [] card=0 curve=false toward=false execution=1 reach=1.5 -> family=[f3] scheme=[1132-1] execution_changed=false problem=[]
[g1] [] card=0 curve=false toward=false execution=2 reach=1.5 -> family=[f3] scheme=[1132-1] execution_changed=true problem=[]
[g1] [] card=0 curve=true toward=true execution=2 reach=1.5 -> family=[f3] scheme=[1131-2] execution_changed=false problem=[]
[g1] [] card=0 curve=true toward=true execution=1 reach=3 -> family=[-] scheme=[-] execution_changed=false problem=[no card of the group covers A = 3.00 m on a curve, wires towards the pole]
[g1] [f2] card=0 curve=false toward=true execution=1 reach=1.5 -> family=[f2] scheme=[1120-1] execution_changed=false problem=[]
[g1] [f2] card=0 curve=false toward=true execution=2 reach=1.5 -> family=[f2] scheme=[1120-1] execution_changed=true problem=[]
[g1] [f2] card=0 curve=false toward=true execution=1 reach=3 -> family=[-] scheme=[-] execution_changed=false problem=[no card of the group covers A = 3.00 m]
[g1] [f4] card=0 curve=false toward=true execution=1 reach=1.5 -> family=[-] scheme=[-] execution_changed=false problem=[no family of the group fits]
[g1] [nofamily] card=0 curve=false toward=true execution=1 reach=1.5 -> family=[-] scheme=[-] execution_changed=false problem=[no family of the group fits]
[g1] [] card=1121 curve=false toward=true execution=1 reach=1.8 -> family=[f2] scheme=[1121-1] execution_changed=false problem=[]
[g1] [] card=1121 curve=false toward=true execution=1 reach=1.5 -> family=[-] scheme=[-] execution_changed=false problem=[no card of the group covers A = 1.50 m on a straight, wires towards the pole]
[g1] [] card=1110 curve=false toward=true execution=3 reach=1.5 -> family=[f1] scheme=[1110-1] execution_changed=true problem=[]
[g1] [f1] card=1120 curve=false toward=true execution=1 reach=1.5 -> family=[-] scheme=[-] execution_changed=false problem=[no card of the group covers A = 1.50 m]
[g1] [f2] card=1120 curve=true toward=true execution=1 reach=1.5 -> family=[f2] scheme=[1120-1] execution_changed=false problem=[]
[g1] [] card=9999 curve=false toward=true execution=1 reach=1.5 -> family=[-] scheme=[-] execution_changed=false problem=[no card of the group covers A = 1.50 m on a straight, wires towards the pole]
[g1] [] card=2001 curve=false toward=true execution=3 reach=1.5 -> family=[-] scheme=[-] execution_changed=false problem=[no card of the group covers A = 1.50 m on a straight, wires towards the pole]
[g1] [f5] card=0 curve=false toward=true execution=1 reach=4.8 -> family=[f5] scheme=[1150-1] execution_changed=false problem=[]
[g1] [f5] card=0 curve=false toward=true execution=1 reach=4.56 -> family=[f5] scheme=[1150-1] execution_changed=false problem=[]
[g1] [f5] card=0 curve=false toward=true execution=1 reach=4.9 -> family=[-] scheme=[-] execution_changed=false problem=[no card of the group covers A = 4.90 m]
[g1] [f5] card=0 curve=false toward=true execution=2 reach=4.7 -> family=[f5] scheme=[1150-1] execution_changed=true problem=[]
[g1] [] card=0 curve=false toward=true execution=1 reach=4.7 -> family=[f5] scheme=[1150-1] execution_changed=false problem=[]
[g2] [] card=0 curve=false toward=true execution=1 reach=1.5 -> family=[f4] scheme=[2001-3] execution_changed=false problem=[]
[g2] [] card=0 curve=true toward=false execution=9 reach=2.5 -> family=[f4] scheme=[2002-1] execution_changed=false problem=[]
[g2] [] card=0 curve=false toward=true execution=1 reach=3.5 -> family=[-] scheme=[-] execution_changed=false problem=[no card of the group covers A = 3.50 m on a straight, wires towards the pole]
[g2] [f4] card=2002 curve=false toward=true execution=1 reach=2 -> family=[f4] scheme=[2002-1] execution_changed=false problem=[]
)=="};

} // namespace

TEST_CASE("catenary catalogue: categories, groups, families, groups of poles and what is wrong with their lines") {
	CHECK(parsed({entries}) == expectedEntries);
}

TEST_CASE("catenary catalogue: a second file goes on where the first ended") {
	CHECK(parsed({entries, second}) == expectedSecond);
}

TEST_CASE("catenary catalogue: the card picked for a group, a family, a card, an execution and a reach") {
	std::vector<Pick> const picks{
	    {"nowhere", "", 0, false, true, 1, 1.5},
	    {"g3", "", 0, false, true, 1, 1.5},
	    {"g1", "", 0, false, true, 1, 1.5},
	    {"g1", "", 0, false, true, 2, 1.5},
	    {"g1", "", 0, false, true, 3, 1.5},
	    {"g1", "", 0, false, true, 2, 2.1},
	    {"g1", "", 0, false, true, 1, 2.1},
	    {"g1", "", 0, false, true, 2, 1.9},
	    {"g1", "", 0, false, true, 1, 1.75},
	    {"g1", "", 0, false, true, 1, 1.45},
	    {"g1", "", 0, false, true, 1, 1.44},
	    {"g1", "", 0, false, true, 1, 2.35},
	    {"g1", "", 0, true, false, 1, 1.5},
	    {"g1", "", 0, true, false, 1, 1.9},
	    {"g1", "", 0, true, false, 1, 2.2},
	    {"g1", "", 0, false, false, 1, 1.5},
	    {"g1", "", 0, false, false, 2, 1.5},
	    {"g1", "", 0, true, true, 2, 1.5},
	    {"g1", "", 0, true, true, 1, 3.0},
	    {"g1", "f2", 0, false, true, 1, 1.5},
	    {"g1", "f2", 0, false, true, 2, 1.5},
	    {"g1", "f2", 0, false, true, 1, 3.0},
	    {"g1", "f4", 0, false, true, 1, 1.5},
	    {"g1", "nofamily", 0, false, true, 1, 1.5},
	    {"g1", "", 1121, false, true, 1, 1.8},
	    {"g1", "", 1121, false, true, 1, 1.5},
	    {"g1", "", 1110, false, true, 3, 1.5},
	    {"g1", "f1", 1120, false, true, 1, 1.5},
	    {"g1", "f2", 1120, true, true, 1, 1.5},
	    {"g1", "", 9999, false, true, 1, 1.5},
	    {"g1", "", 2001, false, true, 3, 1.5},
	    {"g1", "f5", 0, false, true, 1, 4.8},
	    {"g1", "f5", 0, false, true, 1, 4.56},
	    {"g1", "f5", 0, false, true, 1, 4.9},
	    {"g1", "f5", 0, false, true, 2, 4.7},
	    {"g1", "", 0, false, true, 1, 4.7},
	    {"g2", "", 0, false, true, 1, 1.5},
	    {"g2", "", 0, true, false, 9, 2.5},
	    {"g2", "", 0, false, true, 1, 3.5},
	    {"g2", "f4", 2002, false, true, 1, 2.0},
	};
	CHECK(picked(picks) == expectedPicks);
}

TEST_CASE("catenary catalogue: a card picked by hand is taken out of its band of the reach too") {
	catenary::structure_catalog catalog;
	catenary::cantilever_catalog cantilevers;
	std::vector<std::string> errors;
	catalog.parse(lines(catalogue), "catalogue", errors);
	std::vector<std::string> tokens;
	std::istringstream stream{schemes};
	for (std::string word; stream >> word;) {
		tokens.push_back(word);
	}
	cantilevers.parse(tokens, "schemes", errors);
	auto const byHand = [&catalog, &cantilevers](std::string const &Group, int const Card, int const Execution, double const Reach) {
		auto const pick{catenary::CardByHand(catalog, cantilevers, Group, Card, Execution, Reach)};
		return pick.scheme != nullptr ? std::format("{}-{} {} {}", pick.scheme->card, pick.scheme->execution, pick.family->id, pick.execution_changed) : std::string{"-"};
	};
	CHECK(byHand("g1", 1111, 1, 3.0) == "1111-1 f1 false");
	CHECK(byHand("g1", 1110, 2, 0.5) == "1110-2 f1 false");
	CHECK(byHand("g1", 1112, 1, 1.5) == "1112-2 f1 true"); // no execution 1 of this card
	CHECK(byHand("g2", 2001, 1, 4.0) == "2001-3 f4 false"); // the execution goes by the reach
	CHECK(byHand("g2", 1111, 1, 1.9) == "-"); // a card of another group
	CHECK(byHand("g1", 9999, 1, 1.5) == "-");
}

TEST_CASE("catenary catalogue: families of one card by its executions (0167 with other arms)") {
	catenary::structure_catalog catalog;
	catenary::cantilever_catalog cantilevers;
	std::vector<std::string> errors;
	catalog.parse(lines("category special : Special\n"
	                    "group aux special execution reach : Steady arms\n"
	                    "family straight aux cards 0167 executions 11-20 curve no toward yes : On a straight\n"
	                    "family card aux cards 0167 : As on the card\n"
	                    "family heavy aux cards 0167 executions 41 46-50 curve no toward yes : Heavy\n"),
	              "catalogue", errors);
	std::vector<std::string> tokens;
	std::istringstream stream{"assembly A point a wire endassembly scheme 167 1 reach 1.3 1.75 height 1.3 assembly A endscheme scheme 167 2 reach 1.75 2.2 height 1.3 assembly A endscheme "
	                          "scheme 167 11 reach 1.3 1.75 height 1.3 assembly A endscheme scheme 167 41 reach 1.3 1.75 height 1.3 assembly A endscheme "};
	for (std::string word; stream >> word;) {
		tokens.push_back(word);
	}
	cantilevers.parse(tokens, "schemes", errors);
	CHECK(errors.empty());
	auto const execution = [&catalog, &cantilevers](std::string const &Family, bool const Curve, double const Reach) {
		auto const pick{catenary::pick_card(catalog, cantilevers, {"aux", Family, 0, Curve, true, 1, Reach})};
		return pick.scheme != nullptr ? pick.scheme->execution : 0;
	};
	CHECK(execution("card", false, 1.5) == 1); // the executions no other family has
	CHECK(execution("straight", false, 1.5) == 11);
	CHECK(execution("heavy", false, 1.5) == 41);
	CHECK(execution("straight", false, 1.9) == 0); // not one of another family
	CHECK(execution("", false, 1.5) == 11); // by the track: the first family which fits
	CHECK(execution("", true, 1.5) == 1);
	CHECK(catalog.family_of(167, 11)->id == "straight");
	CHECK(catalog.family_of(167, 48)->id == "heavy");
	CHECK(catalog.family_of(167, 2)->id == "card");
	CHECK(catalog.family_of(168, 1) == nullptr);
	auto const byHand{catenary::CardByHand(catalog, cantilevers, "aux", 167, 11, 3.0)};
	REQUIRE(byHand.scheme != nullptr);
	CHECK(byHand.scheme->execution == 11); // out of the band: the arms stay
}
