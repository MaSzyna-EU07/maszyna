#!/usr/bin/env python3
"""Rewrites the signal templates of the game data with the statement of the signal (docs/signalling.md, step 3).

usage: migrate_templates.py <data root> <folder for the new templates> [<folder of the rows>]

The data are only read. A template which can be rewritten goes to the folder given, under its path in scenery/: its cell and the
events of its aspects are replaced with node ... signal ... endsignal, and all the rest stays as it was. What the signal
writes or lights otherwise than the model is taken from the rows of the unit tests (tests/unit/data/signalling, the default). A
template which does anything the signal doesn't stays, and the report says why.
"""

import collections
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import signal_templates as templates  # noqa: E402

# the aspects by the events of the templates
ASPECTS = {'sz1': 'Sz', 'sz': 'Sz', 'sz2': None, 'ms15': 'Ms2', 'm40': 'Ms2', 'uszk': 'dark', 'ciemny': 'dark', 's5a': 'S5',
           's4old': 'S-odw2', 's4new': 'S4', 'sv40': 'S-odw1', 'os4old': 'Os-odw', 'sp4old': 'Sp-odw'}
TRAITS = {'m': 'shunting', '4': 'fouraspects', 'w': 'lefttrack', 'l': 'lastautomatic'}
# the number of the event by which a disc announces the aspect
ANNOUNCED = {'s1': 1, 's2': 2, 's3': 2, 's4': 2, 's5': 2, 'sbls2': 2, 's6': 3, 's7': 3, 's8': 3, 's9': 3, 's10': 4, 's11': 4, 's12': 4,
             's13': 4, 'sbls10': 4, 's10a': 4, 's11a': 4, 's12a': 4, 's13a': 4, 's4old': 2, 's4new': 2, 'sv40': 4}
LEFT_TRACK = re.compile(r'\(p1\)_?w24')
# the parameter which tells whether a main signal is an entry or an exit one: no template and no placement of the game data has it
PLACE = 9
PLACE_ROW = '//$e   - {id: %d, role: text, label: Place, default: none}\n' % PLACE
# what a signal has made for it besides the events of its aspects
MADE = ('(p1)_sem_info', '(p1)_sem_distinfo', '(p1)_wyg_sz', '(p1)_w24', '(p1)_w24off')


class Refused(Exception):
    """Why a template stays as it is"""


def aspect_of(event):
    return ASPECTS[event] if event in ASPECTS else event[0].upper() + event[1:]


def leaves(events, name, depth=0):
    """The events an aspect sets off in the end, of this template or of others: (name, words or None, the way has a condition)"""
    words = events.get(name)
    if words is None or words[0] != 'multiple' or depth > 5:
        return [(name, words, False)]
    # the events of the automatic block come a second later and only from an aspect of their own, as those of the signal do
    if float(words[1]) != 0 and 'sbls' not in name:
        raise Refused('a delay in %s' % name)
    children = words[3:words.index('condition')] if 'condition' in words else words[3:]
    found = [leaf for child in children if child != name and 'wyg' not in child for leaf in leaves(events, child, depth + 1)]
    return [(leaf, of, inner or 'condition' in words) for leaf, of, inner in found]


def rows_of(folder):
    """The differences by the head, the event, the cell and the lamps; what stands for the most used template of the row"""
    found = {}
    for name in ('old_templates.txt', 'templates.txt'):
        for line in templates.text_of(os.path.join(folder, name)).splitlines():
            if line and not line.startswith('#'):
                words = line.split()
                found[tuple(words[:11])] = words[-1]
    return found


class Template:
    """A template read, with what its statement is to say"""

    def __init__(self, root, name, rows):
        self.text = templates.text_of(os.path.join(root, name))
        self.base = name.rsplit('/', 1)[-1]
        self.kind = templates.family(name)
        self.events = templates.events_of(self.text)
        self.aspects, left_track = templates.aspects_of(self.text)
        names = {aspect[0] for aspect in self.aspects}
        self.lamps = templates.lamps_of(os.path.join(root, name), self.base, self.text, names)
        self.head = templates.head_of(self.base, self.kind, self.lamps, names, left_track)
        self.rows = rows
        self.tells = []
        self.models = {}
        self.overrides = {}
        self.distance = None

    def check_kind(self):
        if any(words[0] == 'animation' for words in self.events.values()) or self.head[3] != '0':
            raise Refused('arms')
        if self.head[0] in ('block', 'crossing', 'blocking'):
            raise Refused('kind ' + self.head[0])
        if not self.aspects:
            raise Refused('no aspects')
        if re.search(r'\binclude\b', templates.uncommented(self.text), re.I):
            raise Refused('an include')
        cells = self.cells()
        if len(cells) != (0 if self.head[0] == 'repeater' else 1):
            raise Refused('%d cells' % len(cells))
        expected = '(p1)_sem_distmem' if self.head[0] == 'distant' else '(p1)_sem_mem'
        if cells and cells[0][1].lower() != expected:
            raise Refused('the cell ' + cells[0][1])

    def cells(self):
        return [(found, found[1], found[2]) for found in re.finditer(r'(?im)^[ \t]*node\s+\S+\s+\S+\s+(\S+)\s+memcell\s+(\S+\s+\S+\s+\S+)\s[^\n]*?endmemcell', self.text)]

    def read_aspects(self):
        for name, words in self.events.items():
            short = name[5:]
            if 'wyg' in short and (words[0] != 'multiple' or float(words[1]) != 90):
                raise Refused('the substitute signal goes out in another way')
            if not name.startswith('(p1)') or words[0] != 'multiple' or templates.INNER.match(short) or 'wyg' in short:
                continue
            self.read_aspect(name, short)
        for short, speed, cell, lights in self.aspects:
            if speed != '-':
                raise Refused('reads the next signal')
            self.read_row(short, cell, lights)

    def read_aspect(self, name, short):
        told = set()
        for leaf, words, conditional in leaves(self.events, name):
            foreign = re.fullmatch(r'\(p(\d+)\)_(os|sp)(\d)', leaf)
            if foreign and foreign[1] != '1':
                told.add((int(foreign[1]), int(foreign[3])))
            elif words is None and not leaf.startswith('(p1)'):
                raise Refused('%s launches %s' % (short, re.sub(r'\d+', 'N', leaf)))
            elif words is not None and conditional and words[0] in ('lights', 'updatevalues') and not short.startswith('sbls'):
                raise Refused('%s has a condition' % short)
            elif words is not None:
                self.read_leaf(short, words)
        self.announce(short, told)

    def announce(self, short, told):
        """The parameters of the signals told of the aspect (told: each with its number)"""
        for parameter, number in told:
            expected = int(short[2]) if self.head[0] in ('distant', 'repeater') and short[2:3].isdigit() else ANNOUNCED.get(short, 1)
            if number != expected:
                raise Refused('%s announced as os%d' % (short, number))
            if parameter not in self.tells:
                self.tells.append(parameter)

    def read_leaf(self, short, words):
        if words[0] == 'lights':
            if words[2] not in self.lit() and not LEFT_TRACK.fullmatch(words[2]):
                raise Refused('%s lights %s' % (short, words[2]))
        elif words[0] == 'updatevalues':
            if words[2] not in ('(p1)_sem_mem', '(p1)_sem_distmem'):
                raise Refused('%s writes to %s' % (short, words[2]))
        else:
            raise Refused('%s sets off %s' % (short, words[0]))

    def lit(self):
        """The models the lamps and the stripes are in: {the name: the part}"""
        if self.models:
            return self.models
        targets = {target for _, _, _, lights in self.aspects for target, _ in lights}
        lamps, stripes = len(self.lamps.replace('x', '')), len(self.head[2].replace('-', ''))
        lengths = {target: max(len(values) for _, _, _, lights in self.aspects for name, values in lights if name == target) for target in targets}
        for target, length in lengths.items():
            if length <= lamps and target == '(p1)':
                self.models[target] = 'lamps'
            elif length <= stripes and target != '(p1)':
                self.models[target] = 'stripes'
            elif length == lamps and len(targets) <= 1 + bool(stripes):
                self.models[target] = 'lamps'
            else:
                raise Refused('%d lights of %s for the lamps %s and the stripes %s' % (length, target, self.lamps, self.head[2]))
        if list(self.models.values()).count('lamps') != 1 or list(self.models.values()).count('stripes') > 1:
            raise Refused('the lamps in %d models' % len(self.models))
        if stripes and 'stripes' not in self.models.values():
            raise Refused('the stripes lit by nothing')
        self.check_start(next(name for name, part in self.models.items() if part == 'lamps'))
        return self.models

    def check_start(self, model):
        """A signal lights its stop from the start, so a template which lights it but starts dark stays"""
        lit = any(value != '0' for short, _, _, lights in self.aspects if short in ('s1', 'ms1') for name, values in lights if name == model for value in values)
        if lit and re.search(r'(?im)^[ \t]*node\s+\S+\s+\S+\s+%s\s+model\s[^\n]*?\slights(\s+0)+\s+[a-z]' % re.escape(model), self.text):
            raise Refused('dark until its first event')

    def read_row(self, short, cell, lights):
        self.lit()
        values = ('-', '*', '*') if cell[0] == '*' else (cell[0], templates.number(cell[1]), templates.number(cell[2]))
        if self.head[0] == 'distant' and cell[1] not in ('*', '500', '500.0'):
            if self.distance not in (None, cell[1]):
                raise Refused('two distances')
            self.distance = cell[1]
        row = self.head + (short, '-') + values + (templates.lights_text(lights, self.lamps),)
        difference = self.rows.get(row, 'no row')
        if difference == 'same' or short == 'sz2':
            return
        if difference not in ('cell', 'lights', 'cell+lights'):
            raise Refused('%s: %s' % (short, difference))
        if self.head[0] == 'distant' and difference != 'lights':
            raise Refused('%s: the cell of a disc' % short)
        self.override(aspect_of(short), difference, cell, lights)

    def override(self, aspect, difference, cell, lights):
        words = ''
        if 'cell' in difference:
            command = {'setvelocity': 'SetVelocity', 'shuntvelocity': 'ShuntVelocity'}[cell[0]]
            words += ' cell %s %s %s' % ((command,) + tuple('%g' % float(value) if value != '*' else '-1' for value in cell[1:]))
        if 'lights' in difference:
            if set(self.lit().values()) != {'lamps'}:
                raise Refused('%s lit otherwise, with stripes' % aspect)
            words += ' lights ' + ' '.join(dict(lights)[next(iter(self.lit()))])
        if self.overrides.setdefault(aspect, words) != words:
            raise Refused('%s in two ways' % aspect)

    def statement(self):
        kind, lamps, stripes, _, flags = self.head
        cells = self.cells()
        place = ' '.join(cells[0][2].split()) if cells else '(p2) (p3) (p4)'
        rotation = re.search(r'(?im)^\s*rotate\s+\S+\s+(\(p\d+\))\s', self.text)
        if not rotation:
            raise Refused('no rotation')
        words = 'node -1 0 (p1) signal %s %s kind %s' % (place, rotation[1], kind)
        if kind == 'main':
            words += ' place (p%d)' % PLACE
        words += ' lamps ' + lamps
        if stripes != '-':
            words += ' stripes ' + stripes
        if flags != '-':
            words += ' traits ' + ' '.join(TRAITS[flag] for flag in flags)
        if self.distance:
            words += ' distance ' + self.distance
        words += ''.join(' tells (p%d)' % parameter for parameter in sorted(self.tells))
        words += ''.join(' model %s %s' % (part, model) for model, part in sorted(self.lit().items(), key=lambda item: item[1]))
        left = next((words[2] for words in self.events.values() if words[0] == 'lights' and LEFT_TRACK.fullmatch(words[2])), None)
        if left and 'w' in flags:
            words += ' model lefttrack ' + left
        words += ''.join(' aspect %s%s' % item for item in self.overrides.items())
        return words + ' endsignal'

    def replaced(self, used):
        """The names of the events the signal has in place of the template's own; those used from without which only write to the cell
        or light the lamps stay"""
        names = set()
        for name, words in self.events.items():
            own = words[0] in ('lights', 'updatevalues', 'getvalues', 'multiple') and name.startswith('(p1)')
            foreign_model = words[0] == 'lights' and words[2] not in self.models and not LEFT_TRACK.fullmatch(words[2])
            if not own or foreign_model:
                continue
            made = name in MADE or any(name == '(p1)_' + aspect[0] for aspect in self.aspects) or name[5:] in ('sbls2', 'sbls10')
            if made or name[4:] not in used:
                names.add(name)
        return names

    def rewritten(self, used):
        self.check_kind()
        if '(p%d)' % PLACE in templates.uncommented(self.text) and self.head[0] == 'main':
            raise Refused('the parameter %d of its own' % PLACE)
        self.read_aspects()
        statement = self.statement()
        gone, kept = self.replaced(used), []
        text = re.sub(r'(?im)^[ \t]*event[ \t]+(\S+)[ \t][^\n]*?endevent[ \t]*(//[^\n]*)?\n?',
                      lambda found: '' if found[1].lower() in gone else found[0], self.text)
        left = set(templates.events_of(text))
        if left & gone:
            raise Refused('events over more than one line')
        kept = sorted(left)
        cells = list(re.finditer(r'(?im)^[ \t]*node\s+\S+\s+\S+\s+\S+\s+memcell\s[^\n]*?endmemcell[^\n]*\n?', text))
        if cells:
            text = text[:cells[0].start()] + text[cells[0].end():]
        end = re.search(r'(?im)^[ \t]*endorigin[^\n]*\n?', text)
        if not end:
            raise Refused('no endorigin')
        note = '//(p%d): entry - semafor wjazdowy albo drogowskazowy, exit - wyjazdowy\n' % PLACE if self.head[0] == 'main' else ''
        text = text[:end.end()].rstrip('\n') + '\n\n' + note + statement + '\n' + comments_gone(text[end.end():])
        if self.head[0] == 'main':
            text = described(text)
        return text, kept


def described(text):
    """The parameter of the place added to the description, which the editor fills in; it lists only a template with every parameter
    up to the last one described, so those left out before it are described as unused"""
    rows = list(re.finditer(r'(?m)^//\$e {3}- \{id: (\d+),[^\n]*\n', text))
    if not rows:
        return text
    known = {int(row[1]) for row in rows}
    unused = ''.join('//$e   - {id: %d, role: free, label: Unused, default: none}\n' % at for at in range(max(known) + 1, PLACE))
    return text[:rows[-1].end()] + unused + PLACE_ROW + text[rows[-1].end():]


def comments_gone(text):
    """What is left after the model, without the comments which stood by the events taken out"""
    lines = [line for line in text.split('\n') if line.strip()]
    kept = [line for at, line in enumerate(lines) if not line.lstrip().startswith('//') or (at + 1 < len(lines) and not lines[at + 1].lstrip().startswith('//'))]
    while kept and kept[-1].lstrip().startswith('//'):
        kept.pop()
    return ''.join('\n' + line for line in kept) + ('\n' if kept else '')


def under(folder, name):
    """The path of the name in the folder; a name which leads out of it, by .. or as a path of its own, raises ValueError"""
    base = os.path.realpath(folder)
    path = os.path.realpath(os.path.join(base, name))
    if not path.startswith(os.path.join(base, '')):
        raise ValueError('%s: out of %s' % (name, base))
    return path


def wanted_events(files, placed_by):
    """The templates and the parts of names each name of an event of a signal placed is made of"""
    wanted = collections.defaultdict(set)
    for _, signals in files.values():
        for template, words in signals:
            if words and template in placed_by:
                for event in placed_by[template]:
                    wanted[words[0] + event].add((template, event))
    return wanted


def used_parts(root, files, placed_by):
    """Of each template: the parts of names after that of the signal which anything outside of the signal templates uses"""
    used, wanted = collections.defaultdict(set), wanted_events(files, placed_by)
    for name in files:
        if templates.family(name):
            continue
        with open(under(root, name), 'rb') as file:
            data = file.read().lower()
        if b'event' not in data:
            continue
        for word in set(re.split(rb'[\s;,]+', re.sub(rb'//[^\n]*', b'', data))):
            for template, event in wanted.get(word.decode('cp1250', 'replace'), ()):
                used[template].add(event)
    return used


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 1
    root, out = os.path.join(sys.argv[1], 'scenery'), sys.argv[2]
    rows = rows_of(sys.argv[3] if len(sys.argv) > 3 else os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'tests', 'unit', 'data', 'signalling'))
    files = templates.scan(root)
    placed = collections.Counter(template for _, signals in files.values() for template, _ in signals)
    names = sorted(name for name in files if templates.family(name) and (name in placed or name.startswith(templates.EDITOR)))
    events = {name: [event[4:] for event in templates.events_of(templates.text_of(os.path.join(root, name))) if event.startswith('(p1)')] for name in names}
    used = used_parts(root, files, events)
    reasons, done = collections.defaultdict(list), []
    for name in names:
        try:
            text, kept = Template(root, name, rows).rewritten(used[name])
        except Refused as reason:
            reasons[str(reason)].append(name)
            continue
        done.append(name)
        path = under(out, name)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'w', encoding='cp1250', newline='\r\n') as file:
            file.write(text)
        inner = [event for event in kept if event[4:] in used[name] and not event.endswith('_shp')]
        if inner:
            print('kept    %s: %s' % (name, ' '.join(inner)))
    for reason, found in sorted(reasons.items(), key=lambda item: -sum(placed[name] for name in item[1])):
        print('stays   %-60s %3d templates, placed %5d: %s' % (reason, len(found), sum(placed[name] for name in found), ' '.join(found[:4])))
    for title, among in (('older', [name for name in names if not name.startswith(templates.EDITOR)]), ('of the editor', [name for name in names if name.startswith(templates.EDITOR)])):
        new = [name for name in among if name in done]
        print('%s: %d of %d templates rewritten, placed %d of %d times' % (title, len(new), len(among), sum(placed[name] for name in new), sum(placed[name] for name in among)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
