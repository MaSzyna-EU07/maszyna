#!/usr/bin/env python3
"""Reads the signal templates of the game data and the signals the sceneries place by them (docs/signalling.md, step 3).

usage: signal_templates.py <data root> --rows <folder>   writes templates.txt and old_templates.txt of the unit tests
                                                         (tests/unit/data/signalling): what each event of each template
                                                         writes into the memory cell and lights
       signal_templates.py <data root> --links           reports the links between the placed signals: the next signal,
                                                         the warning disc, the repeaters, and the names which lead nowhere
       signal_templates.py <data root> --signs           reports what the signs tell the trains, and how many of those in
                                                         the scenarios have their event launched by anything

It only reads the data. The last column of the rows, what the model does otherwise, is kept from the file there was; a row
which wasn't in it gets a question mark, and the test then says what it is.
"""

import collections
import os
import re
import sys
from concurrent.futures import ThreadPoolExecutor

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'editor'))
import signal_headers  # noqa: E402

KINDS = {'main': 'main', 'block': 'block', 'crossing': 'crossing', 'warning': 'distant', 'repeater': 'repeater', 'shunt': 'shunting',
         'stop': 'main', 'substitute': 'main'}
EDITOR = 'pkp/semafory/'
SEPARATORS = r'[\s;,]+'
INCLUDE = re.compile(rb'\binclude[\s;,]+([^\s;,]+)', re.I)
# events which aren't an aspect: the movements of the arms, the lamps of the night, the parts of the other events, the indicators
INNER = re.compile(r'(anim|auto|dzienny|nocny|dzwiek|lizak|przeslona|tarcza|zmien|changedir|zeruj|shp|sygsz|ligh|sem|w19|w20|w24|gas)')
NOTHING = (None, 'none', 'brak', '-', '0', 'x', 'null')


def family(name):
    base = name.rsplit('/', 1)[-1]
    return next((kind for pattern, kind in signal_headers.FAMILIES if pattern.search(base)), None)


# Sonar S8707, here, in rows_before() and in write_rows(): false positives, the folders of the game data and of the tests, named by the user
# of a tool they run
def text_of(path):
    with open(path, encoding='cp1250', errors='replace') as file:  # NOSONAR
        return file.read()


def uncommented(text):
    return re.sub(r'//[^\n]*', ' ', text)


def scan(root):
    """Of each file of the sceneries: the files it includes, and the signals it places as (template, parameters)"""
    files = []
    for folder, folders, names in os.walk(root):
        folders[:] = [name for name in folders if name != '.svn']
        files += [os.path.join(folder, name) for name in names if name.lower().endswith(('.scn', '.scm', '.inc', '.ctr'))]

    def read(path):
        with open(path, 'rb') as file:
            data = re.sub(rb'//[^\n]*', b'', file.read())
        included, signals = set(), []
        for found in INCLUDE.finditer(data):
            name = found[1].decode('cp1250', 'replace').replace('\\', '/').lower()
            included.add(name)
            if family(name):
                words = re.split(SEPARATORS, data[found.end():found.end() + 400].decode('cp1250', 'replace').lower())
                words = [word for word in words if word]
                signals.append((name, words[:words.index('end')] if 'end' in words else words))
        return os.path.relpath(path, root).replace('\\', '/').lower(), (included, signals)

    with ThreadPoolExecutor(8) as pool:
        return dict(pool.map(read, files))


def words_with(data, parts):
    """The words of the text which have one of the parts in them"""
    if not any(part in data for part in parts):
        return set()
    return {word.decode('cp1250', 'replace') for word in set(re.split(rb'[\s;,]+', data)) if any(part in word for part in parts)}


def scan_signs(root):
    """Of each file: the files it includes, the signs it places as (template, parameters), and its words which may name an event
    of a sign"""
    sign = re.compile(r'(2?w\d|we\d|rezonator|shp\.)')
    event = (b'info', b'warning', b'_shp', b'radiochannel')

    def read(path):
        with open(path, 'rb') as file:
            data = file.read()
        name = os.path.relpath(path, root).replace('\\', '/').lower()
        lower = data.lower()
        if b'include' not in lower and not any(part in lower for part in event):
            return name, (set(), [], set())
        data = re.sub(rb'//[^\n]*', b'', lower)
        included, signs = set(), []
        for found in INCLUDE.finditer(data):
            template = found[1].decode('cp1250', 'replace').replace('\\', '/')
            included.add(template)
            if sign.match(template.rsplit('/', 1)[-1]):
                words = [word for word in re.split(SEPARATORS, data[found.end():found.end() + 400].decode('cp1250', 'replace')) if word]
                signs.append((template, tuple(words[:words.index('end')] if 'end' in words else words)))
        return name, (included, signs, words_with(data, event))

    paths = []
    for folder, folders, names in os.walk(root):
        folders[:] = [name for name in folders if name != '.svn']
        paths += [os.path.join(folder, name) for name in names if name.lower().endswith(('.scn', '.scm', '.inc', '.ctr'))]
    with ThreadPoolExecutor(8) as pool:
        return dict(pool.map(read, paths))


def sign_events(root, name):
    """The events of a sign a train takes, by name: the command and its values"""
    path = os.path.join(root, name)
    if not os.path.exists(path):
        return {}
    events = events_of(text_of(path))
    return {event: ' '.join(words[6:9]) for event, words in events.items() if words[0] == 'putvalues'}


def named_event(event, parameters):
    """The name of an event of a template with the parameters of a sign placed by it"""
    return re.sub(r'\(p(\d+)\)', lambda place: parameters[int(place[1]) - 1] if len(parameters) >= int(place[1]) else 'none', event)


def placed_events(root, files, within, events):
    """((the file, the place in it, the command), the event) of the signs of the files; events: those of each template, by its name"""
    for name in within:
        for at, (template, parameters) in enumerate(files[name][1]):
            for event, command in events.setdefault(template, sign_events(root, template)).items():
                yield (name, at, command), named_event(event, parameters)


def report_signs(root):
    files, events, found = scan_signs(root), {}, {}
    for scenario in (name for name in files if name.endswith('.scn')):
        within = closure(files, scenario)
        words = set().union(*(files[name][2] for name in within))
        for key, event in placed_events(root, files, within, events):
            found[key] = found.get(key, False) or event in words
    counts = collections.Counter((key[2], launched) for key, launched in found.items())
    for command in sorted({command for command, _ in counts}, key=lambda command: -counts[(command, True)] - counts[(command, False)]):
        print('%-44s in the scenarios %5d, launched %5d' % (command, counts[(command, True)] + counts[(command, False)], counts[(command, True)]))


def events_of(text):
    words = [word for word in re.split(SEPARATORS, uncommented(text).lower()) if word]
    events, at = {}, 0
    while at < len(words):
        if words[at] == 'event' and 'endevent' in words[at:]:
            end = words.index('endevent', at)
            events[words[at + 1]] = words[at + 2:end]
            at = end
        at += 1
    return events


def next_speed(event):
    """The speed at the next signal a conditional event needs: in the cell of the next signal, or in the second cell of the
    signal, which the next one writes"""
    if 'condition' not in event or 'memcompare' not in event:
        return None
    values = (event[event.index('memcompare') + 1:] + ['*'] * 3)[:3]
    if event[2] == '(p1)_sem_mem2':
        return values[2] if values[2] != '*' else None
    if '_sem_mem' in event[2] and not event[2].startswith('(p1)'):
        return values[1] if values[1] != '*' else None
    return None


def joined(first, second):
    """A way after which another one is gone"""
    return (second[0] if second[0] != '-' else first[0], [new if new != '*' else old for old, new in zip(first[1], second[1])], first[2] + second[2])


def aspect_parts(event):
    """The events of the signal itself a multiple event sets off which make its aspect"""
    for part in event[3:]:
        if part == 'condition':
            break
        if part.startswith('(p1)') and 'wyg' not in part and not part.endswith(('_w24off', '_w24')):
            yield part


def ways(events, name, depth=0):
    """Each way the event goes: (the speed at the next signal or -, the cell written, the lamps lit)"""
    event = events.get(name)
    nothing = ('-', ['*'] * 3, [])
    if not event or depth > 5:
        return [nothing]
    if event[0] == 'updatevalues':
        return [('-', (event[3:6] + ['*'] * 3)[:3], [])]
    if event[0] == 'lights':
        return [('-', ['*'] * 3, [(event[2], event[3:])])]
    if event[0] != 'multiple':
        return [nothing]

    common, choices = nothing, []
    for part in aspect_parts(event):
        found = ways(events, part, depth + 1)
        if any(way[0] != '-' for way in found):
            choices += [way for way in found if way[0] != '-']
        else:
            common = joined(common, found[0])
    result = [joined(common, choice) for choice in choices] or [common]
    speed = next_speed(event)
    return [(speed if speed is not None and way[0] == '-' else way[0], way[1], way[2]) for way in result]


def aspects_of(text):
    """(event, next speed, cell, lamps) of the events which are asked of the signal from without"""
    events, result = events_of(text), []
    for name in events:
        short = name[5:]
        if not name.startswith('(p1)_') or '_sem_' in name or 'wyg' in short or INNER.match(short):
            continue
        for speed, cell, lights in ways(events, name):
            lights = [(target, values) for target, values in lights if not re.search(r'(w24|w20|w19|w21)[a-z0-9]*$', target)]
            if cell != ['*'] * 3 or lights:
                result.append((short, speed, cell, lights))
    return result, '(p1)_w24' in events


def lamps_of(path, name, text, rows):
    info, _ = signal_headers.examine(path, name)
    if name.startswith('sk'):
        return 'b' if rows & {'sz', 'sz1'} else ''
    lamps = info['lamps'] if info else ''
    if not lamps:
        for line in text.splitlines():
            if line.lower().lstrip('/ ').startswith('komory:'):
                words = [word.strip().lower() for word in line.split(':', 1)[1].split(',')]
                lamps = ''.join(next((letter for start, letter in signal_headers.COLOURS if word.startswith(start)), '') for word in words)
                break
    if not lamps and re.match(r'(tsosp|top)', name):
        return 'bbpp'
    return lamps


def arms_of(name, rows):
    if rows & {'od1', 'z2'} or name.startswith('mk'):
        return 1
    if rows & {'ot1', 'sr3'}:
        return 2
    return 1 if 'sr1' in rows else 0


def flags_of(name, kind, rows, left_track):
    flags = ('m' if rows & {'ms2', 'm40'} and kind == 'main' else '') + ('4' if kind == 'block' and 's3' in rows else '')
    flags += ('w' if left_track else '') + ('l' if kind == 'block' and 'w18' in name else '')
    return flags or '-'


def head_of(name, kind, lamps, rows, left_track):
    kind = 'blocking' if re.match(r'(tzm|z1)', name) else KINDS[kind]
    stripes = ('z' if rows & {'s6', 's7', 's8', 's9'} else '') + ('p' if rows & {'s10a', 's11a', 's12a', 's13a'} else '')
    return kind, lamps or '-', stripes or '-', str(arms_of(name, rows)), flags_of(name, kind, rows, left_track)


def number(value):
    if value == '*':
        return value
    return '500' if value.startswith('(p') else '%g' % float(value)


def lights_text(lights, lamps):
    if not lights:
        return '-'
    by_target = dict(lights)
    main = by_target.pop('(p1)', [])
    values = main + ['0'] * (len(lamps.replace('x', '')) - len(main))
    for target in sorted(by_target):
        values += by_target[target]
    return ','.join(values)


def rows_before(path):
    """The comments of the file of the rows there was, and the last word of each of its rows"""
    comments, before = [], {}
    if os.path.exists(path):
        with open(path, encoding='utf-8') as file:  # NOSONAR
            for line in file:
                if line.startswith('#'):
                    comments.append(line)
                elif line.strip():
                    words = line.split()
                    before[tuple(words[:11])] = words[-1]
    return comments, before


def rows_of(root, name):
    """The rows of a template, one for each way of each of its aspects"""
    file = os.path.join(root, name)
    text, base = text_of(file), name.rsplit('/', 1)[-1]
    aspects, left_track = aspects_of(text)
    events = {aspect[0] for aspect in aspects}
    lamps = lamps_of(file, base, text, events)
    head = head_of(base, family(name), lamps, events, left_track)
    for event, speed, cell, lights in aspects:
        values = ('-', '*', '*') if cell[0] == '*' else (cell[0], number(cell[1]), number(cell[2]))
        yield head + (event, speed if speed == '-' else number(speed)) + values + (lights_text(lights, lamps),)


def write_rows(root, placed, names, path):
    comments, before = rows_before(path)
    rows = {}
    for name in names:
        for row in rows_of(root, name):
            rows.setdefault(row, []).append((placed.get(name, 1), name[:-4]))
    with open(path, 'w', encoding='utf-8', newline='\n') as file:  # NOSONAR
        file.writelines(comments)
        for row, sources in rows.items():
            most = max(sources, key=lambda source: source[0])[1].replace(EDITOR, '')
            file.write(' '.join(row + (most, str(sum(count for count, _ in sources)), before.get(row, '?'))) + '\n')
    new = sum(1 for row in rows if row not in before)
    print('%s: %d templates, placed %d times, %d rows, %d new' % (os.path.basename(path), len(names), sum(placed.get(name, 1) for name in names), len(rows), new))


def link_roles(root, name):
    """What the parameters from the seventh on lead to: next, disc, repeater, rear, crossing"""
    roles = {}
    path = os.path.join(root, name)
    for place, suffix in re.findall(r'\(p(\d+)\)([^\s;,]*)', uncommented(text_of(path)).lower()):
        if int(place) < 7:
            continue
        if suffix.startswith(('_sem_mem', '_sem_distmem')):
            role = 'crossing' if family(name) == 'crossing' else 'next'
        elif re.match(r'_(os|od|ot)\d', suffix):
            role = 'disc'
        elif re.match(r'_sp\d', suffix):
            role = 'repeater'
        elif re.match(r'_(s\d+a?|sbls\d+|ciemny|uszk)$', suffix):
            role = 'rear'
        else:
            continue
        roles.setdefault(int(place), set()).add(role)
    return roles


def closure(files, start):
    seen, waiting = set(), [start]
    while waiting:
        name = waiting.pop()
        if name in seen or name not in files:
            continue
        seen.add(name)
        for included in files[name][0]:
            waiting += [included, os.path.normpath(os.path.join(os.path.dirname(name), included)).replace('\\', '/')]
    return seen


def signals_of(files, scenario, known):
    """The signals of the scenario by name: (the file, the template, the parameters)"""
    return {words[0]: (file, template, words) for file in closure(files, scenario) for template, words in files[file][1] if words and template in known}


def links_of(signal, roles):
    """The names the signal gives, each with its role"""
    words = signal[2]
    return [(role, words[place - 1] if len(words) >= place else None) for place, kinds in roles[signal[1]].items() for role in kinds]


def add_links(links, here, roles):
    """Adds what each name the signals of a scenario give leads to there; one found in any scenario counts as found"""
    for name, signal in here.items():
        for role, target in links_of(signal, roles):
            key = (signal[0], name, signal[1], role, target)
            if target in here:
                links[key] = family(here[target][1])
            else:
                links.setdefault(key, 'none' if target in NOTHING else 'absent')


def report_links(root, files):
    templates = {template for _, signals in files.values() for template, _ in signals}
    roles = {template: link_roles(root, template) for template in templates if os.path.exists(os.path.join(root, template))}
    links, signals = {}, set()
    for scenario in (name for name in files if name.endswith('.scn')):
        here = signals_of(files, scenario, roles)
        signals.update((signal[0], name) for name, signal in here.items())
        add_links(links, here, roles)
    print('%d signals in the %d scenarios' % (len(signals), sum(name.endswith('.scn') for name in files)))
    counts = collections.Counter((family(key[2]), key[3], found) for key, found in links.items())
    for (kind, role, found), count in sorted(counts.items(), key=lambda item: (item[0][:2], -item[1])):
        print('%6d  %-10s %-9s -> %s' % (count, kind, role, found))
    for key in sorted(key for key, found in links.items() if found == 'absent' and key[3] != 'crossing'):
        print('absent  %s: %s (%s) %s %s' % key)


def main():
    if len(sys.argv) < 3 or sys.argv[2] not in ('--rows', '--links', '--signs') or (sys.argv[2] == '--rows' and len(sys.argv) < 4):
        print(__doc__)
        return 1
    root = os.path.join(sys.argv[1], 'scenery')
    if sys.argv[2] == '--signs':
        report_signs(root)
        return 0
    files = scan(root)
    if sys.argv[2] == '--links':
        report_links(root, files)
        return 0
    placed = collections.Counter(template for _, signals in files.values() for template, _ in signals)
    editor = sorted(name for name in files if name.startswith(EDITOR) and family(name))
    old = sorted(name for name in placed if not name.startswith(EDITOR) and name in files)
    # each of the editor's templates counts once, as no scenery places them yet
    write_rows(root, {}, editor, os.path.join(sys.argv[3], 'templates.txt'))
    write_rows(root, placed, old, os.path.join(sys.argv[3], 'old_templates.txt'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
