/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/stringhash.h"
#include <unordered_map>
#include <unordered_set>
#include <string>
#include <algorithm>
#include <cstdint>
#include <deque>
#include <iterator>
#include <numeric>
#include <optional>
#include <ranges>
#include <span>
#include <vector>

// the place in the scenery file of the statement being loaded, while the statements of a scenery load in another order than the
// file's (docs/world-format-eu07.md, D4): a repeated name then goes to the item of the later statement, as a load in the order of the
// file gives it, whatever order the statements load in. none otherwise: the item inserted later takes the name, as it always did
inline std::optional<std::uint64_t> &
table_statement_order() {
    static std::optional<std::uint64_t> order;
    return order;
}

// world.regions: each item of a table has its birth, the order it first came into the table in. an item made anew in place of one let go
// of takes the birth of that one, and the table goes back into the order of the births, as if the item had never left: the places in
// the tables (the ids of the events, "#12" of a snapshot) then don't depend on what was let go of and loaded again since
namespace table_births {

// the places of the items in the order of their births, those of the same birth in their order
inline std::vector<std::size_t>
order( std::vector<std::uint64_t> const &Births ) {
    std::vector<std::size_t> places( Births.size() );
    std::iota( places.begin(), places.end(), std::size_t { 0 } );
    std::ranges::stable_sort( places, [ &Births ]( std::size_t const Left, std::size_t const Right ) { return Births[ Left ] < Births[ Right ]; } );
    return places; }

// the items put in the order of the places given
template <typename Sequence_>
void
reorder( Sequence_ &Items, std::vector<std::size_t> const &Order ) {
    Sequence_ ordered;
    for( auto const place : Order ) {
        ordered.push_back( Items[ place ] ); }
    Items = std::move( ordered ); }

// where the item of each place went in that order
inline std::vector<std::size_t>
moves( std::vector<std::size_t> const &Order ) {
    std::vector<std::size_t> places( Order.size() );
    for( std::size_t index = 0; index < Order.size(); ++index ) {
        places[ Order[ index ] ] = index; }
    return places; }

// the births of the items, from the births of the places of a table: 0 for one not in it
template <typename Sequence_, typename Type_>
std::vector<std::uint64_t>
of( Sequence_ const &Items, std::vector<std::uint64_t> const &Births, std::span<Type_ * const> Wanted ) {
    std::unordered_map<Type_ const *, std::size_t> places;
    for( std::size_t index = 0; index < Items.size(); ++index ) {
        if( Items[ index ] != nullptr ) {
            places.emplace( Items[ index ], index ); } }
    std::vector<std::uint64_t> births;
    births.reserve( Wanted.size() );
    for( auto const *item : Wanted ) {
        auto const found { places.find( item ) };
        births.push_back( found != places.end() && found->second < Births.size() ? Births[ found->second ] : 0 ); }
    return births; }

// the births the items made anew got as they came in (Holes) are theirs no more: the later ones close up, so the items which came in for
// the first time since have the births they'd have had with nothing let go of, and so does the next item (Last, the latest birth)
inline void
close_holes( std::vector<std::uint64_t> &Births, std::uint64_t &Last, std::vector<std::uint64_t> Holes ) {
    std::ranges::sort( Holes );
    for( auto &birth : Births ) {
        if( birth > Holes.front() ) {
            birth -= static_cast<std::uint64_t>( std::ranges::lower_bound( Holes, birth ) - Holes.begin() ); } }
    Last -= Holes.size(); }

// the items given take the births given (0: none), in the births of the places of a table, whose latest birth is Last. returns: the
// order of the places by their births, empty when none of the items is in the table
template <typename Sequence_, typename Type_>
std::vector<std::size_t>
settle( Sequence_ const &Items, std::vector<std::uint64_t> &Births, std::uint64_t &Last, std::span<Type_ * const> Reborn, std::span<std::uint64_t const> Given ) {
    std::unordered_map<Type_ const *, std::uint64_t> reborn;
    for( std::size_t index = 0; index < std::min( Reborn.size(), Given.size() ); ++index ) {
        if( Given[ index ] != 0 ) {
            reborn.emplace( Reborn[ index ], Given[ index ] ); } }
    Births.resize( Items.size(), 0 );
    std::vector<std::uint64_t> holes;
    for( std::size_t index = 0; index < Items.size(); ++index ) {
        if( auto const lookup { reborn.find( Items[ index ] ) }; lookup != reborn.end() ) {
            holes.push_back( Births[ index ] );
            Births[ index ] = lookup->second; } }
    if( holes.empty() ) {
        return {}; }
    close_holes( Births, Last, std::move( holes ) );
    return order( Births ); }

} // namespace table_births

template <typename Type_>
class basic_table {

public:
    basic_table() = default;
    // the table owns its items: a copy of it would delete them again
    basic_table( basic_table const & ) = delete;
    basic_table &operator=( basic_table const & ) = delete;
    basic_table( basic_table && ) = delete;
    basic_table &operator=( basic_table && ) = delete;
// destructor
    ~basic_table() {
        for( auto *item : m_items ) {
			if (item)
				delete item; } }
// methods
    // adds provided item to the collection. returns: true if there's no duplicate with the same name, false otherwise
    bool
        insert( Type_ *Item, std::string itemname ) {
            m_items.emplace_back( Item );
            // the order of the item: its statement in the file while statements load out of order, after every item before otherwise
            auto const order { table_statement_order().value_or( m_lastorder + 1 ) };
            m_lastorder = std::max( m_lastorder, order );
            m_orders.resize( m_items.size(), 0 );
            m_orders.back() = order;
            m_births.resize( m_items.size(), 0 );
            ++m_lastbirth;
            m_births.back() = m_lastbirth;
            if( true == itemname.empty() || itemname == "none" ) {
                return true;
            }
            auto const itemhandle { m_items.size() - 1 };
            // add item name to the map
            auto mapping = m_itemmap.emplace( std::move( itemname ), itemhandle );
            if( true == mapping.second ) {
                return true;
            }
            // item with this name already exists; update mapping to point to the later one, for backward compatibility. with the
            // statements loading in the order of the file the later one is the one inserted now, as it always was
            if( order >= m_orders[ mapping.first->second ] ) {
                mapping.first->second = itemhandle;
            }
            return false; }
	bool insert (Type_ *Item)
	{
		return insert(Item, Item->name());
	}
    // world.regions: as insert(), for an item the simulation makes on the run rather than loads with the scenery (TTrack::NullCreate()):
    // it takes no birth, so the items coming in after it are born as they'd be without it, as in a session which makes it later
    bool
        insert_unborn( Type_ *Item ) {
            auto const unique { insert( Item ) };
            m_births.back() = 0;
            --m_lastbirth;
            return unique; }
    // changes the name specified item is found by; empty text or "none" leaves the item without one.
    // NOTE: the name held by the item itself is for the caller to change afterwards.
    // returns: false if the name is in use by another item or the item isn't in the collection, true otherwise
    bool
        rename( Type_ const *Item, std::string const &Name ) {
            auto const named { false == Name.empty() && Name != "none" };
            if( named ) {
                auto const taken { m_itemmap.find( Name ) };
                if( taken != m_itemmap.end()
                 && m_items[ taken->second ] != nullptr
                 && m_items[ taken->second ] != Item ) {
                    return false; } }
            // the current name leads to the item unless the item has none, or shares it with an item added later
            auto itemhandle { m_items.size() };
            if( auto const current { m_itemmap.find( Item->name() ) }; current != m_itemmap.end()
             && m_items[ current->second ] == Item ) {
                itemhandle = current->second;
                m_itemmap.erase( current ); }
            else {
                auto const lookup { std::ranges::find( m_items, Item ) };
                if( lookup == m_items.end() ) {
                    return false; }
                itemhandle = static_cast<std::size_t>( std::distance( m_items.begin(), lookup ) ); }
            if( named ) {
                m_itemmap[ Name ] = itemhandle; }
            return true; }
	void purge (std::string const &Name)
	{
		auto lookup = m_itemmap.find( Name );
		if (lookup == m_itemmap.end())
			return;
		delete m_items[lookup->second];

		detach(Name);
	}
	// the item of the name leaves the table, and is the caller's from now on. its place stays, empty: the names lead to the items by
	// their places, and the ids handed out are places too, so closing it up would move every item after it. take_out() does close up
	void detach (std::string const &Name)
	{
		auto lookup = m_itemmap.find( Name );
		if (lookup == m_itemmap.end())
			return;

		m_items[lookup->second] = nullptr;
		m_itemmap.erase(lookup);
	}
	uint32_t find_id( std::string const &Name) const {
		auto lookup = m_itemmap.find( Name );
		return lookup != m_itemmap.end() ? static_cast<uint32_t>(lookup->second) : static_cast<uint32_t>(-1);
	}
	void purge (Type_ *Item)
	{
		// an item is in the table once. The catenary deletes and makes anew the parts of a cantilever or an anchor while loading,
		// among some 300 000 models, in the order they were made: the place after the one purged last is tried first, then
		// the places from the end, where the items added lately are
		auto place { m_items.size() };
		if (m_purged + 1 < m_items.size() && m_items[m_purged + 1] == Item) {
			place = m_purged + 1;
		}
		else if (auto const found { std::ranges::find(m_items | std::views::reverse, Item) }; found.base() != m_items.begin()) {
			place = static_cast<std::size_t>(std::distance(m_items.begin(), found.base())) - 1;
		}
		if (place == m_items.size()) {
			return;
		}
		delete m_items[place]; // NOSONAR: owned by the table as a plain pointer, as everywhere in basic_table
		m_items[place] = nullptr;
		m_purged = place;
	}
    // takes the items Taken picks out of the table: the rest keep their order, and their names lead to them as before; a name
    // of an item taken out leads to the latest item of the name left, if any. the items taken out are the caller's to delete.
    // returns: them, in their order
    template <typename Predicate_>
    std::vector<Type_ *>
        take_out( Predicate_ const &Taken ) {
            std::vector<Type_ *> out;
            auto constexpr gone { static_cast<std::size_t>( -1 ) };
            std::vector<std::size_t> places( m_items.size(), gone );
            type_sequence items;
            std::vector<std::uint64_t> orders;
            std::vector<std::uint64_t> births;
            for( std::size_t index = 0; index < m_items.size(); ++index ) {
                auto *item { m_items[ index ] };
                if( item != nullptr && Taken( item ) ) {
                    out.push_back( item );
                    continue; }
                places[ index ] = items.size();
                items.push_back( item );
                orders.push_back( index < m_orders.size() ? m_orders[ index ] : 0 );
                births.push_back( index < m_births.size() ? m_births[ index ] : 0 ); }
            if( out.empty() ) {
                return out; }
            m_items = std::move( items );
            m_orders = std::move( orders );
            m_births = std::move( births );
            std::unordered_set<std::string, string_hash, std::equal_to<>> orphaned;
            for( auto entry { m_itemmap.begin() }; entry != m_itemmap.end(); ) {
                if( auto const place { places[ entry->second ] }; place != gone ) {
                    entry->second = place;
                    ++entry; }
                else {
                    orphaned.insert( entry->first );
                    entry = m_itemmap.erase( entry ); } }
            if( orphaned.empty() ) {
                return out; }
            // one pass over the items left for all the names
            for( std::size_t index = 0; index < m_items.size(); ++index ) {
                if( m_items[ index ] == nullptr || false == orphaned.contains( m_items[ index ]->name() ) ) {
                    continue; }
                auto const [ entry, added ] { m_itemmap.try_emplace( m_items[ index ]->name(), index ) };
                if( false == added && m_orders[ index ] >= m_orders[ entry->second ] ) {
                    entry->second = index; } }
            return out; }
    // the order of the item of the place among the statements of the scenery (insert())
    std::uint64_t
        order( std::size_t const Index ) const {
            return Index < m_orders.size() ? m_orders[ Index ] : 0; }
    // world.regions: the birth of the item of the place (table_births); with nothing let go of, the place plus one. an item without a
    // birth of its own (insert_unborn()) comes after all the items with one, in the order those without one came in
    std::uint64_t
        birth( std::size_t const Index ) const {
            if( Index >= m_births.size() ) {
                return 0; }
            if( m_births[ Index ] != 0 ) {
                return m_births[ Index ]; }
            return m_lastbirth + 1 + static_cast<std::uint64_t>( std::ranges::count( std::span { m_births }.first( Index ), std::uint64_t { 0 } ) ); }
    // the latest birth: how many items came into the table, those let go of counted once
    std::uint64_t
        last_birth() const {
            return m_lastbirth; }
    // world.regions: the births of the items (table_births), in their order. 0 for one not in the table
    std::vector<std::uint64_t>
        births_of( std::span<Type_ * const> Items ) const {
            return table_births::of( m_items, m_births, Items ); }
    // world.regions: the items made anew in place of items let go of take the births of those (births_of(), 0 for none), and the table
    // goes back into the order of the births, the names leading to the same items as before
    void
        settle( std::span<Type_ * const> Items, std::span<std::uint64_t const> Births ) {
            auto const order { table_births::settle( m_items, m_births, m_lastbirth, Items, Births ) };
            if( order.empty() ) {
                return; }
            m_orders.resize( m_items.size(), 0 );
            table_births::reorder( m_items, order );
            table_births::reorder( m_orders, order );
            table_births::reorder( m_births, order );
            auto const moved { table_births::moves( order ) };
            for( auto &[ name, place ] : m_itemmap ) {
                place = moved[ place ]; } }
    // locates item with specified name. returns pointer to the item, or nullptr
    Type_ *
        find( std::string const &Name ) const {
            auto lookup = m_itemmap.find( Name );
            return lookup != m_itemmap.end() ? m_items[lookup->second] : nullptr; }

protected:
// types
    using type_sequence = std::deque<Type_ *>;
    using index_map = std::unordered_map<std::string, std::size_t>;
// members
    type_sequence m_items;
    index_map m_itemmap;
    // the order of each item, and the latest one, see insert()
    std::vector<std::uint64_t> m_orders;
    std::uint64_t m_lastorder { 0 };
    // the birth of each item, and the latest one, see table_births
    std::vector<std::uint64_t> m_births;
    std::uint64_t m_lastbirth { 0 };
    // the place of the item purged last, see purge()
    std::size_t m_purged { 0 };

public:
    // data access
    type_sequence &
        sequence() {
            return m_items; }
    type_sequence const &
        sequence() const {
            return m_items; }

};
