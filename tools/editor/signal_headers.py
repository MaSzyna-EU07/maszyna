#!/usr/bin/env python3
"""Writes //$e descriptions into the signal templates of the scenery directory, so the editor can place them.

usage: signal_headers.py <data root> [--write] [--sidecar]
without --write it only reports what it would write; --sidecar writes them beside the data, in editor/templates, the
templates left as they are
"""

import os
import re
import sys

from editor_headers import LINEMARK, body_lines, decode, load, sidecar, write

FAMILIES = [
    (re.compile(r'^ss[dow]?\d'), 'main'),
    (re.compile(r'^sk(\d|-un)'), 'main'),
    (re.compile(r'^sbl\d'), 'block'),
    (re.compile(r'^(tsosp|top)'), 'crossing'),
    (re.compile(r'^(ts\d|tk\d)'), 'warning'),
    (re.compile(r'^(ps\d|sp3)'), 'repeater'),
    (re.compile(r'^(ms\d|zs2nb)'), 'shunt'),
    (re.compile(r'^(zs1c|zs2cb|tzm|z1)'), 'stop'),
    (re.compile(r'^sz(i|k|y|yn|-ksztalt\d?)\.inc$'), 'substitute'),
]

COLOURS = [('zielon', 'z'), ('czerwon', 'c'), ('pomara', 'p'), ('żółt', 'p'), ('biał', 'b'), ('mleczn', 'b'), ('niebiesk', 'n'), ('ślep', 'x'), ('brak', 'x')]


def tokens(text):
    text = re.sub(r'//[^\n]*', ' ', text)
    text = re.sub(r'/\*.*?\*/', ' ', text, flags=re.S)
    return re.split(r'[\s;]+', text.lower())


def statements(words, keyword):
    out = []
    idx = 0
    while idx < len(words):
        if words[idx] == keyword:
            if keyword == 'event':
                stop = idx
                while stop < len(words) and words[stop] != 'endevent':
                    stop += 1
            else:
                stop = idx + 10
            out.append(words[idx:stop])
        idx += 1
    return out


GUESSED = ('kind', 'mount', 'lamps', 'lean', 'read')


def flow_items(inner):
    """The key: value pieces of a YAML flow map written on one line, its nested maps and quoted strings kept whole."""
    items, depth, quote, start = [], 0, '', 0
    for idx, char in enumerate(inner):
        if quote:
            if char == quote and inner[idx - 1] != '\\':
                quote = ''
        elif char in '"\'':
            quote = char
        elif char in '{[':
            depth += 1
        elif char in '}]':
            depth -= 1
        elif char == ',' and depth == 0:
            items.append(inner[start:idx].strip())
            start = idx + 1
    if inner[start:].strip():
        items.append(inner[start:].strip())
    return items


def kept_of(text, file=''):
    """What a description written before has that the guesses mustn't replace: the keys of its signal map other than the guessed
    ones (arms, aspects, repeats...), its description, its parameters from 6 on, by id. Only a signal map written on one line is
    kept; one written as a block is told of, its keys are lost"""
    lines = [line[len(LINEMARK):].strip() for line in text.splitlines() if line.startswith(LINEMARK)]
    signal, description, params = [], None, {}
    for line in lines:
        if line.startswith('signal:'):
            inner = line[len('signal:'):].strip()
            if inner.startswith('{') and inner.endswith('}'):
                signal = [item for item in flow_items(inner[1:-1]) if item.split(':', 1)[0].strip() not in GUESSED]
            else:
                print('WARNING %s: its signal map isn\'t written on one line as {...}, its keys written by hand aren\'t kept' % (file or '?'), file=sys.stderr)
        elif line.startswith('description:'):
            description = line[len('description:'):].strip()
        elif line.startswith('- {id:'):
            found = re.match(r'- \{id:\s*(\d+)', line)
            if found and int(found.group(1)) >= 6:
                params[int(found.group(1))] = line[2:]
    return signal, description, params


# the commands a train reads: of a signal, and of a crossing warning disc, its speed at the crossing
COMMANDS = ('setvelocity', 'shuntvelocity', 'setproximityvelocity', 'pointvelocity')


def placement_fault(words, count):
    """Why the template can't be placed the way the editor does it, empty when it can"""
    if 'origin' not in words or words[words.index('origin') + 1:words.index('origin') + 4] != ['(p2)', '(p3)', '(p4)']:
        return 'no origin (p2) (p3) (p4)'
    if 'rotate' not in words or words[words.index('rotate') + 1:words.index('rotate') + 4] != ['0', '(p5)', '0']:
        return 'no rotate 0 (p5) 0'
    if count < 5:
        return 'fewer than 5 parameters'
    return ''


def memory_cells(words):
    """The command each memory cell of the template holds at first, by the name of the cell"""
    return {n[3]: n[8] for n in statements(words, 'node') if len(n) > 8 and n[4] == 'memcell'}


def gives_velocity(event, cells):
    """Whether the event gives a train a speed: from one of the cells, or by itself"""
    return (len(event) > 4 and event[2] == 'getvalues' and cells.get(event[4]) in COMMANDS) or (len(event) > 8 and event[2] == 'putvalues' and event[8] in COMMANDS)


def read_event(words, cells):
    """The event of the template a train reads, empty without one"""
    events = statements(words, 'event')
    read = ''
    for e in events:
        if gives_velocity(e, cells) and e[1].startswith('(p1)') and (not read or e[1].endswith('_sem_info')):
            read = e[1]
    # the older crossing warning discs (top.inc, tsosp.inc) set off the getvalues of their cell from a multiple event, which is
    # the one on the track
    if read and not read.endswith('_sem_info'):
        wrapper = next((e[1] for e in events if len(e) > 3 and e[2] == 'multiple' and read in e[3:] and e[1].endswith('_sem_info')), '')
        read = wrapper or read
    return read


def kind_fault(kind, cells, read):
    """Why a signal of the kind can't be described, empty when it can"""
    if kind is None:
        return 'not a signal family'
    if kind == 'repeater' and cells:
        return 'repeater with a memory cell'
    if kind in ('main', 'block', 'shunt', 'stop', 'substitute') and not read and cells:
        return 'memory cell which no event reads for the train'
    return ''


def chamber_lamps(lines):
    """The lamps by the comment which lists the chambers of the head"""
    for line in lines:
        if line.lower().lstrip('/ ').startswith('komory:'):
            words = [word.strip().lower() for word in line.split(':', 1)[1].split(',')]
            return ''.join(next((c for prefix, c in COLOURS if word.startswith(prefix)), '') for word in words)
    return ''


def lamps_and_lean(model, lines):
    """The lamps of the head and the side it leans to, by the name of its model, the lamps else by the comment"""
    lamps = ''
    lean = ''
    m = re.match(r'sem/[a-z]+_(\d)_([lpyk])_([a-z]+)[_.]', model)
    if m:
        lamps = m.group(3)
        lean = {'l': 'left', 'y': 'right', 'p': '', 'k': ''}[m.group(2)]
    else:
        m = re.match(r'sem/karzelki/k(?:[a-z]*?\d|tm|to|s)([zcpbnx]+)[.+]', model) or re.match(r'sem/glowice/(?:s|to)\d(?:i|y[lp])([zcpbnx]+)_dd\.', model)
        if m:
            lamps = m.group(1)
    return lamps or chamber_lamps(lines), lean


def mount_of(model, models_used, file, body):
    if 'karzelki/' in model or re.search(r'k(w\d+)?(\+.*)?\.inc$', file) or 'pod_betonowa' in body:
        return 'dwarf'
    if '_drb_' in model and not any(('slupy/' in m or 'post' in m or 'drabinki/' in m) for m in models_used):
        return 'gantry'
    return 'mast'


def first_comment(lines):
    """The first comment with a text at the top of the template, as its description"""
    for line in lines:
        stripped = line.strip()
        if not stripped:
            continue
        if not stripped.startswith('//'):
            break
        stripped = stripped.lstrip('/').strip()
        if stripped.lower().startswith('typ:'):
            stripped = stripped[4:].strip()
        if stripped:
            return stripped
    return ''


def said_lean(description, lean):
    """The side the description says the head leans to, the one given when it says none"""
    said = description.lower()
    if 'w lewo' in said:
        return 'left'
    if 'w prawo' in said:
        return 'right'
    if 'prost' in said:
        return ''
    return lean


def params_of(count, kept_params, body):
    params = [
        "{id: 1, role: name, label: Name, default: A}",
        "{id: 2, role: pos.x}",
        "{id: 3, role: pos.y}",
        "{id: 4, role: pos.z}",
        "{id: 5, role: rot.y}",
    ]
    if count >= 6:
        params.append(kept_params.get(6) or ("{id: 6, role: texture, label: Plate, default: 0_nothing}" if 'tabl/(p6)' in body.lower() else "{id: 6, role: text, label: Symbol, default: none}"))
    for id in range(7, count + 1):
        label = 'Linked signal' if id == 7 else 'Parameter %d' % id
        params.append(kept_params.get(id) or "{id: %d, role: text, label: %s, default: none}" % (id, label))
    return params


def signal_map(kind, mount, lamps, lean, read):
    signal = ['kind: ' + kind, 'mount: ' + mount]
    if lamps:
        signal.append('lamps: ' + lamps)
    if lean:
        signal.append('lean: ' + lean)
    if read:
        signal.append('read: "' + read + '"')
    return signal


def examine(path, file):
    raw = load(path)
    text, encoding = decode(raw, 'utf-8')
    kept_signal, kept_description, kept_params = kept_of(text, file)
    lines = body_lines(text)
    body = '\n'.join(lines)
    words = tokens(body)
    count = max([int(m) for m in re.findall(r'\(p(\d+)\)', body)] or [0])

    fault = placement_fault(words, count)
    if fault:
        return None, fault

    models = [n for n in statements(words, 'node') if len(n) > 9 and n[4] == 'model']
    head = next((n for n in models if n[3].startswith('(p1)')), None)
    if head is None:
        return None, 'no model named after (p1)'
    model = head[9]

    cells = memory_cells(words)
    read = read_event(words, cells)
    kind = next((k for pattern, k in FAMILIES if pattern.search(file)), None)
    fault = kind_fault(kind, cells, read)
    if fault:
        return None, fault
    if kind in ('warning', 'repeater'):
        read = ''

    lamps, lean = lamps_and_lean(model, lines)
    mount = mount_of(model, [n[9] for n in models], file, body)
    description = first_comment(lines)
    lean = said_lean(description, lean)
    params = params_of(count, kept_params, body)

    # the keys written by hand stay: the arms, the aspects, the events a disc repeats
    signal = signal_map(kind, mount, lamps, lean, read) + kept_signal
    header = [
        'version: 1',
        'name: ' + file[:-4],
        'category: signal',
    ]
    if kept_description:
        header.append('description: ' + kept_description)
    elif description:
        header.append('description: "' + description.replace('\\', '\\\\').replace('"', '\\"') + '"')
    header.append('signal: {' + ', '.join(signal) + '}')
    header.append('params:')
    header += ['  - ' + p for p in params]
    return {'raw': raw, 'text': text, 'encoding': encoding, 'header': header, 'kind': kind, 'model': model, 'read': read, 'lamps': lamps, 'mount': mount, 'lean': lean, 'count': count}, ''


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    root = os.path.join(sys.argv[1], 'scenery')
    writing = '--write' in sys.argv
    files = sorted(f for f in os.listdir(root) if f.endswith('.inc'))
    files += ['pkp/semafory/' + f for f in sorted(os.listdir(os.path.join(root, 'pkp', 'semafory'))) if f.endswith('.inc')]
    done = []
    skipped = []
    for file in files:
        name = os.path.basename(file).lower()
        if not any(pattern.search(name) for pattern, _ in FAMILIES):
            continue
        info, reason = examine(os.path.join(root, file), name)
        if info is None:
            skipped.append((file, reason))
            continue
        done.append((file, info))

    for file, info in done:
        print('%-34s %-10s %-6s %-6s %-6s p%d %-22s %s' % (file, info['kind'], info['mount'], info['lean'] or '-', info['lamps'] or '-', info['count'], info['read'] or '-', info['model']))
    for file, reason in skipped:
        print('SKIP %-34s %s' % (file, reason))
    kinds = {}
    for _, info in done:
        kinds[info['kind']] = kinds.get(info['kind'], 0) + 1
    print('described: %d %s, skipped: %d' % (len(done), kinds, len(skipped)))

    if writing:
        write(sys.argv[1], 'scenery', 'signals', done)
    if '--sidecar' in sys.argv:
        sidecar(sys.argv[1], 'scenery', done)
    return 0


if __name__ == '__main__':
    sys.exit(main())
