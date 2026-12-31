/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Catenary: the described catalogue of the structures for the editor (data/traction_catalog.txt, a file written by hand).
// The cards of the cantilevers of traction_cantilevers.txt and the masts of traction_supports.txt in categories, groups and families
// with plain descriptions, so that whoever puts them knows what it is. The card is chosen from the family and the distance from the mast (range A).
// The code doesn't depend on the rest of the simulator (C++17, the standard library only).
#pragma once
#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace catenary {

class cantilever_catalog;
struct cantilever_scheme;

struct catalog_category {
    std::string id;
    std::string title;
    std::string text;                   // description (lines "text")
};

// group: what the user chooses (e.g. "tubular tilting, volume 3"); the family in the group is chosen by itself from the position
struct catalog_group {
    std::string id;
    std::string category;
    std::string title;
    std::string text;
    bool execution_user { true };       // the version is chosen by the user (false: by the range A, as with tee sections)
    double stagger { -1.0 };            // stagger of the wires of new masts of this group (m, "stagger <m>"; Jan, 2026-10-30: the zero ones 120x - 0); negative - of the panel / zigzag
    std::vector<std::pair<int, std::string>> executions; // descriptions of the versions (exec <n> : <description>)
};

// family: cards for the same use (e.g. straight track, stagger towards the mast)
struct catalog_family {
    std::string id;
    std::string group;
    std::string title;
    std::string text;
    std::string image;                  // picture (path of the texture relative to the folder of the simulator); empty = none
    std::vector<int> cards;             // cards in the order of the choice
    std::vector<int> executions;        // only these versions of the cards ("executions <from>-<to>"); empty - those no other family has
    int curve { -1 };                   // 1 curve, 0 straight, -1 doesn't matter
    int toward { -1 };                  // 1 stagger towards the mast, 0 away from the mast, -1 doesn't matter, 2 by the number of the card (odd = towards the mast)
    double stagger { -1.0 };            // stagger of the wires of new masts of this family (m, "stagger <m>"; Jan, 2026-10-30: 0120, 0160, 070x, 079x - 0); negative - of the group
    bool fits( bool Curve, bool Toward, int Card ) const;
};

// group of masts (e.g. "lattice 161x on pile foundations")
struct catalog_polegroup {
    std::string id;
    std::string title;
    std::string text;
    std::string foundation;             // piles, cast; empty = not stated
    std::string site;                   // line (open line), station (level of a station), platform (platform); empty = not stated
    bool no_switch { false };           // masts of this group don't stand at switches (the editor reports an error)
    std::vector<std::string> poles;
};

class structure_catalog {
public:
    // loads a file; returns false when it can't be opened. errors in its content go to Errors
    bool load( std::string const &Filename, std::vector<std::string> &Errors );
    // reads the content given as lines (without the line ends)
    void parse( std::vector<std::string> const &Lines, std::string const &Source, std::vector<std::string> &Errors );

    std::vector<catalog_category> const &categories() const { return m_categories; }
    std::vector<catalog_group> const &groups() const { return m_groups; }
    std::vector<catalog_family> const &families() const { return m_families; }
    std::vector<catalog_polegroup> const &polegroups() const { return m_polegroups; }
    catalog_group const *group( std::string_view Id ) const;
    catalog_family const *family( std::string_view Id ) const;
    // the family the card belongs to; nullptr when there is none
    catalog_family const *family_of( int Card ) const;
    // the same for a version of the card: a card may have a family for each set of arms (0167); without such a family - the family of the card
    catalog_family const *family_of( int Card, int Execution ) const;
    // whether the family has this version of the card
    bool FamilyTakes( catalog_family const &Family, int Card, int Execution ) const;
    // the group of masts the mast belongs to; nullptr when there is none
    catalog_polegroup const *polegroup_of( std::string const &Pole ) const;
    // how many contact wires a set of arms holds (entry "arms <n> <parts>"); 0 - not described
    int arms_contacts( std::string const &Part ) const;
    // how many contact wires a card in a version holds (by its set of arms, the role "arms"); 0 - unknown (without arms
    // or the set isn't described): fits every catenary
    int contacts_of( cantilever_scheme const &Scheme ) const;
    bool empty() const { return m_groups.empty(); }

private:
    std::vector<catalog_category> m_categories;
    std::vector<catalog_group> m_groups;
    std::vector<catalog_family> m_families;
    std::vector<catalog_polegroup> m_polegroups;
    std::map<std::string, int, std::less<>> m_arms;  // set of arms -> number of the contact wires
};

// result of the choice of a card
struct catalog_pick {
    catalog_family const *family { nullptr };
    cantilever_scheme const *scheme { nullptr };
    bool execution_changed { false };   // the chosen version doesn't exist for this A - another one taken
    std::string problem;                // why there is no card; empty when there is one
};

// what a card is chosen by: the group and the user's choices, the position of the mast and the catenary
struct card_query {
    std::string group;
    std::string family;         // empty: chosen from the position
    int card { 0 };             // 0: any
    bool curve { false };
    bool toward { false };
    int execution { 0 };
    double reach { 0.0 };
    int contacts { 0 };         // 0: any
};

// choice of a card of a group: the family which fits the curve and the stagger (or the one given), in it the first card whose range A
// covers the reach - in the version given, when the user chooses the version (and when there is none, another one with this range),
// otherwise any one with this range. card > 0: only this card.
// contacts > 0: number of the contact wires of the catenary - versions with arms for another number are left out (Jan, 2026-11-07)
catalog_pick pick_card( structure_catalog const &Catalog, cantilever_catalog const &Cantilevers, card_query const &Query );

// card chosen by hand, also when none of its ranges A holds Reach: the version as in pick_card, and when it comes from A - the one with the
// nearest range. scheme == nullptr: the card isn't in the group or its arms are for another number of wires
catalog_pick CardByHand( structure_catalog const &Catalog, cantilever_catalog const &Cantilevers, std::string const &Group, int Card, int Execution,
    double Reach, int Contacts = 0 );

} // namespace catenary
