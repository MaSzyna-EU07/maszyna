/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "scene/scenenodegroups.h"
#include "utilities/Globals.h"
#include "scene/sortednames.h"

#include "utilities/transparenthash.h"
#include "world/Event.h"
#include "world/MemCell.h"

#include "model/AnimModel.h"
#include "widgets/map_objects.h"
#include "world/worldgeometry.h"

namespace scene {

node_groups Groups;

// requests creation of a new node group. returns: handle to the group
scene::group_handle
node_groups::create( bool const Separate ) {

    if( false == Separate ) {
        m_activegroup.push( create_handle() );
        return handle();
    }
    // a handle no other group has, see make()
    auto group { std::max<group_handle>( 2, static_cast<group_handle>( m_groupmap.size() + 1 ) ) };
    while( m_groupmap.contains( group ) ) {
        ++group;
    }
    // NOTE: registered before the nodes come, so that a group nested in this one doesn't get the same handle
    m_groupmap[ group ];
    m_activegroup.push( group );

    return handle();
}

// indicates creation of current group ended. returns: handle to the parent group or null_handle if group stack is empty
scene::group_handle
node_groups::close()
{
    if( false == m_activegroup.empty() ) {

        auto const closinggroup { m_activegroup.top() };
        m_activegroup.pop();
        // if the completed group holds only one item and there's no chance more items will be added, disband it
        if( true == m_activegroup.empty()
         || m_activegroup.top() != closinggroup ) {

            auto lookup { m_groupmap.find( closinggroup ) };
            if( lookup != m_groupmap.end()
             && lookup->second.nodes.size() + lookup->second.events.size() <= 1 ) {

				erase( lookup );
            }
        }
    }

    return handle();
}

bool node_groups::assign_cross_switch(map::track_switch& sw, std::string const &sw_name, std::string const &id, size_t idx) const
{
    sw.action[idx] = simulation::Events.FindEvent(sw_name + ":" + id);
    if (!sw.action[idx])
        sw.action[idx] = simulation::Events.FindEvent(sw_name + id);

    if (!sw.action[idx])
        return false;

    auto const *multi = dynamic_cast<multi_event*>(sw.action[idx]);

    if (!multi)
        return false;

    auto names = multi->dump_children_names();
    for (auto &name : names) {
        name = name.substr(sw_name.size());
        if (name.size() > 4)
            continue;

        auto const pos_a = static_cast<int>(name.find_last_of('a'));
        auto const pos_b = static_cast<int>(name.find_last_of('b'));
        auto const pos_c = static_cast<int>(name.find_last_of('c'));
        auto const pos_d = static_cast<int>(name.find_last_of('d'));

        auto const pos_0 = static_cast<int>(name.find_last_of('0'));
        auto const pos_1 = static_cast<int>(name.find_last_of('1'));

        int pos;

        if (pos_a > pos_b && pos_a > pos_c && pos_a > pos_d)
            pos = 0;
        else if (pos_b > pos_a && pos_b > pos_c && pos_b > pos_d)
            pos = 1;
        else if (pos_c > pos_a && pos_c > pos_b && pos_c > pos_d)
            pos = 2;
        else
            pos = 3;

        sw.preview[idx][pos] = pos_0 > pos_1 ? '0' : '1';
    }

    return true;
}

void
node_groups::update_map() const
{
	map::Objects.entries.clear();

    std::unordered_map<std::string, std::shared_ptr<map::track_switch>, transparent_string_hash, std::equal_to<>> last_switch_map;

	for (auto const &[key, group] : m_groupmap) {
		// named models and the events of the group by their names, sorted once the group turns out to hold a semaphore, each
		// with its place in the group. nested groups are flattened, so a group can hold millions of nodes, most of them nameless
		// scenery, and tens of thousands of events; going through all of them for each semaphore took minutes (45 s of the
		// loading of tomaszewo). the ones whose names start with the name of the semaphore are a range of the sorted list
		sorted_names namedmodels;
		sorted_names eventsbyname;
		bool namedmodelscollected = false;

		for (basic_node *node : group.nodes) {
			if (std::string const postfix { "_sem_mem" }; typeid(*node) == typeid(TMemCell) && node->name().ends_with(postfix)) {
				std::string sem_name = node->name().substr(0, node->name().length() - postfix.length());

				auto sem_info = std::make_shared<map::semaphore>();
				map::Objects.entries.push_back(sem_info);

				sem_info->location = world_geometry::plan_point(node->location());
				sem_info->memcell = static_cast<TMemCell*>(node);
				sem_info->name = sem_name;

				if (false == namedmodelscollected) {
					for (std::size_t index = 0; index < group.nodes.size(); ++index)
						if (false == group.nodes[index]->name().empty() && dynamic_cast<TAnimModel*>(group.nodes[index]) != nullptr)
							namedmodels.emplace_back(group.nodes[index]->name(), index);
					std::ranges::sort(namedmodels);
					for (std::size_t index = 0; index < group.events.size(); ++index)
						eventsbyname.emplace_back(group.events[index]->name(), index);
					std::ranges::sort(eventsbyname);
					namedmodelscollected = true;
				}

				for (auto const index : places_starting_with(eventsbyname, sem_name)) {
					auto *groupEvent { group.events[index] };
					if (groupEvent->name().substr(sem_name.length()).find("sem") == std::string::npos) {
						sem_info->events.push_back(groupEvent);
					}
				}

				for (auto const index : places_starting_with(namedmodels, sem_name))
					sem_info->models.push_back(static_cast<TAnimModel *>(group.nodes[index]));
			}

            if (Global.map_manualswitchcontrol) {
                if (auto *track = dynamic_cast<TTrack*>(node)) {
                    if (track->eType != tt_Switch)
                        continue;

                    if (std::array const actions { simulation::Events.FindEvent(track->name() + "+"), simulation::Events.FindEvent(track->name() + "-") }; actions[0] && actions[1]) {
                        auto map_launcher = std::make_shared<map::track_switch>();
                        map::Objects.entries.push_back(map_launcher);

                        map_launcher->location = world_geometry::plan_point(node->location());
                        map_launcher->name = node->name();
                        map_launcher->action[0] = actions[0];
                        map_launcher->action[1] = actions[1];
                        map_launcher->track[0] = track;
                        map_launcher->preview[0][0] = '0';
                        map_launcher->preview[1][0] = '1';

                        continue;
                    }

                    std::string sw_name = track->name();
                    if (sw_name.size() <= 2)
                        continue;

                    char lastc = sw_name.back();
                    sw_name.pop_back();
                    if (sw_name.back() == '_')
                        sw_name.pop_back();

                    if (!(simulation::Events.FindEvent(sw_name + ":ac") || simulation::Events.FindEvent(sw_name + "ac")))
                        continue;

                    std::shared_ptr<map::track_switch> last_switch;

                    if (auto it = last_switch_map.find(sw_name); it != last_switch_map.end()) {
                        last_switch = it->second;
                    } else {
                        last_switch = std::make_shared<map::track_switch>();
                        last_switch->name = sw_name;
                        last_switch_map.try_emplace(sw_name, last_switch);
                    }

                    if (lastc < 'a' || lastc > 'd')
                        continue;

                    last_switch->track[lastc - 'a'] = track;
                    // all four tracks of the cross switch have to be known before it's assigned
                    if (!std::ranges::all_of(last_switch->track, [](TTrack const *Track) { return Track != nullptr; }))
                        continue;

                    if (!assign_cross_switch(*last_switch, sw_name, "ac", 0))
                        continue;
                    if (!assign_cross_switch(*last_switch, sw_name, "ad", 1))
                        continue;
                    if (!assign_cross_switch(*last_switch, sw_name, "bc", 2))
                        continue;
                    if (!assign_cross_switch(*last_switch, sw_name, "bd", 3))
                        continue;

                    last_switch->location = world_geometry::plan_point((last_switch->track[0]->location() + last_switch->track[1]->location() + last_switch->track[2]->location() + last_switch->track[3]->location()) / 4.0);
                    map::Objects.entries.push_back(last_switch);

                    last_switch_map.erase(sw_name);
                }
            } else {
                if (auto *launcher = dynamic_cast<TEventLauncher*>(node)) {
                    if (!launcher || !launcher->Event1 || !launcher->Event2)
                        continue;

                    auto map_launcher = std::make_shared<map::launcher>();
                    map::Objects.entries.push_back(map_launcher);

                    map_launcher->location = world_geometry::plan_point(node->location());
                    map_launcher->name = node->name();
                    map_launcher->first_event = launcher->Event1;
                    map_launcher->second_event = launcher->Event2;
                    if (map_launcher->name.empty())
                        map_launcher->name = launcher->Event1->name();

                    if (launcher->Event1->name().find_first_of("-+:") != std::string::npos)
                        map_launcher->type = map::launcher::type_e::track_switch;
                    else
                        map_launcher->type = map::launcher::type_e::level_crossing;
                }
            }
		}
	}
}

// returns current active group, or null_handle if group stack is empty
group_handle
node_groups::handle() const {

    return m_activegroup.empty() ? null_handle : m_activegroup.top();
}

// places provided node in specified group
void
node_groups::insert( scene::group_handle const Group, scene::basic_node *Node ) {

    // TBD, TODO: automatically unregister the node from its current group?
    auto const previousgroup { Node->group() };
    Node->group( Group );

    if( Group == null_handle ) { return; }

    auto &nodesequence { m_groupmap[ Group ].nodes };
    // a node which wasn't a member of the group can't be on its list, which saves the search through the list.
    // it matters as a group can be large, the root group of a scenery holds nearly all its nodes
    if( previousgroup != Group
     || std::ranges::find( nodesequence, Node ) == std::end( nodesequence ) ) {
        // don't add the same node twice
        nodesequence.emplace_back( Node );
    }
}

// places provided event in specified group
void
node_groups::insert( scene::group_handle const Group, basic_event *Event ) {

    // TBD, TODO: automatically unregister the event from its current group?
    auto const previousgroup { Event->group() };
    Event->group( Group );

    if( Group == null_handle ) { return; }

    auto &eventsequence { m_groupmap[ Group ].events };
    // same as with the nodes, the list is searched only for an event which already was a member of the group
    if( previousgroup != Group
     || std::ranges::find( eventsequence, Event ) == std::end( eventsequence ) ) {
        // don't add the same node twice
        eventsequence.emplace_back( Event );
    }
}

// sends basic content of the class in legacy (text) format to provided stream
void
node_groups::export_as_text( std::ostream &Output, bool Dirty ) const {
    for( auto const &[ key, group ] : m_groupmap ) {
		bool any = false;
        for( auto *node : group.nodes ) {
			if (node->dirty() != Dirty)
				continue;
            // HACK: auto-generated memory cells aren't exported, so we check for this
            // TODO: is_exportable as basic_node method
            if( typeid(*node) == typeid(TMemCell)
             && false == static_cast<TMemCell *>(node)->is_exportable ) {
                continue;
            }

			if (!any)
				Output << "group\n";
			any = true;

            node->export_as_text( Output );
        }
        for( auto const *groupEvent : group.events ) {
			if (Dirty || false == groupEvent->m_exportable)
				continue;

			if (!any)
				Output << "group\n";
			any = true;

            groupEvent->export_as_text( Output );
        }
		if (any)
			Output << "endgroup\n";
    }
}

// removes specified group from the group list and group information from the group's nodes
void
node_groups::erase( group_map::const_iterator Group ) {

    for( auto *node : Group->second.nodes ) {
        node->group( null_handle );
    }
    for( auto *groupEvent : Group->second.events ) {
        groupEvent->group( null_handle );
    }
    m_groupmap.erase( Group );
}

group_handle
node_groups::make( std::vector<scene::basic_node *> const &Nodes ) {

    // a handle no other group has, past the first one, which the editor treats as no group at all
    auto handle { std::max<group_handle>( 2, static_cast<group_handle>( m_groupmap.size() + 1 ) ) };
    while( m_groupmap.contains( handle ) ) {
        ++handle;
    }
    for( auto *node : Nodes ) {
        leave( node );
        m_loose.erase( node );
        insert( handle, node );
    }
    m_rewrite.insert( handle );
    return handle;
}

void
node_groups::dissolve( scene::group_handle const Group ) {

    auto const lookup { m_groupmap.find( Group ) };
    if( lookup == m_groupmap.end() ) { return; }
    for( auto const *node : lookup->second.nodes ) {
        m_loose.insert( node );
    }
    m_rewrite.erase( Group );
    erase( lookup );
}

void
node_groups::remove( scene::basic_node *Node ) {

    leave( Node );
    m_loose.erase( Node );
}

void
node_groups::remove( basic_event *Event ) {

    auto const lookup { m_groupmap.find( Event->group() ) };
    if( lookup == m_groupmap.end() ) { return; }
    std::erase( lookup->second.events, Event );
    if( lookup->second.nodes.empty() && lookup->second.events.empty() ) {
        m_rewrite.erase( lookup->first );
        m_groupmap.erase( lookup );
    }
}

void
node_groups::leave( scene::basic_node *Node ) {

    auto const group { Node->group() };
    Node->group( null_handle );
    auto const lookup { m_groupmap.find( group ) };
    if( lookup == m_groupmap.end() ) { return; }
    auto &nodes { lookup->second.nodes };
    std::erase(nodes, Node );
    if( nodes.empty() && lookup->second.events.empty() ) {
        // a group made in the editor goes with its last node
        m_rewrite.erase( group );
        m_groupmap.erase( lookup );
    }
}

bool
node_groups::relocating( scene::basic_node const *Node ) const {

    return ( m_loose.contains( Node ) ) || ( m_rewrite.contains( Node->group() ) );
}

std::vector<scene::group_handle>
node_groups::rewritten() const {

    return { std::begin( m_rewrite ), std::end( m_rewrite ) };
}

std::vector<scene::basic_node *>
node_groups::loose() const {

    std::vector<scene::basic_node *> nodes;
    for( auto const *node : m_loose ) {
        nodes.emplace_back( const_cast<scene::basic_node *>( node ) );
    }
    return nodes;
}

void
node_groups::saved() {

    m_rewrite.clear();
    m_loose.clear();
}

// creates handle for a new group
group_handle
node_groups::create_handle() {
    // NOTE: for simplification nested group structure are flattened
    return m_activegroup.empty() ? m_groupmap.size() + 1 : // new group isn't created until node registration
	                               m_activegroup.top();
}

} // scene

//---------------------------------------------------------------------------
