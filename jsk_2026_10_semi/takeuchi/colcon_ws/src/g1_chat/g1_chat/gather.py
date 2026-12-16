"""Gathering information inside a natural conversation (the Gather action).

A GatherSession holds the items to find out and their status. Before each
reply the chat node runs one extraction call (structured output) that
updates the status from the conversation, and the reply prompt gets a
section that steers the next reply: respond to small talk, react to odd
answers, ask the next missing item, or close once everything is known.

Pure Python (no ROS / no network) so it can be unit tested.
"""

import json
import re

from .schema import parse_schema, validation_error

STATUSES = ('answered', 'done', 'no_preference', 'unclear', 'not_yet')
DONE = ('answered', 'done')    # statuses that finish an item
# item types and the statuses the extraction may return for each
TYPES = {
    'question': ('answered', 'no_preference', 'unclear', 'not_yet'),
    'chat': ('done', 'not_yet'),
    'instruct': ('done', 'unclear', 'not_yet'),
}
DEFAULT_DONE_WHEN = {
    'question': 'the user clearly gave an acceptable value',
    'chat': 'the topic has been talked about for a while and the conversation naturally ended',
    'instruct': 'the user understood and did (or agreed to do) what the robot asked',
}
NAME_RE = re.compile(r'^[a-zA-Z_][a-zA-Z0-9_]{0,63}$')

EXTRACT_SYSTEM = (
    'You track what a robot has learned from a user in a spoken conversation '
    '(speech recognition text, may contain recognition errors). For every item decide:\n'
    'Items have a type. question: ask for a value (statuses below). chat: free small talk '
    'about a topic, status done / not_yet only, judged by the item\'s done_when. instruct: the '
    'robot tells the user to do something; done when done_when holds (e.g. the user agrees or '
    'is seen doing it), unclear if the user refused, did not understand or cannot do it, '
    'not_yet otherwise. chat/instruct items never have a "value".\n'
    'For question items:\n'
    '- answered: the user clearly gave an acceptable value (accepting a suggestion of the '
    'robot counts). Put the value in "value", following the item description.\n'
    '- no_preference: the user said they have none / do not know / leave it to the robot.\n'
    '- unclear: the user\'s latest reply about this item was strange, off-topic, a joke, '
    'impossible or not a valid value. Say why in "note".\n'
    '- not_yet: not talked about yet.\n'
    'Keep earlier answered values unless the user changes them. Never invent values.')


class GatherSession:

    def __init__(self, items, context='', closing_instruction=''):
        if isinstance(items, str):
            items = json.loads(items)
        if not isinstance(items, list) or not items:
            raise ValueError('items must be a non-empty JSON list')
        self.items = []
        for it in items:
            name = it.get('name', '')
            if not NAME_RE.match(name):
                raise ValueError(f'invalid item name {name!r}')
            schema = it.get('schema') or {'type': 'string'}
            parse_schema(json.dumps(schema))
            typ = it.get('type', 'question')
            if typ not in TYPES:
                raise ValueError(f'item {name}: type must be one of {list(TYPES)}, got {typ!r}')
            self.items.append({'name': name, 'type': typ,
                               'description': it.get('description', name),
                               'done_when': it.get('done_when', DEFAULT_DONE_WHEN[typ]),
                               'min_turns': int(it.get('min_turns', 0)),
                               'max_turns': int(it.get('max_turns', 0)),   # 0 = no limit
                               'schema': schema, 'instruction': it.get('instruction', ''),
                               'required': bool(it.get('required', True)),
                               'image': bool(it.get('image', False))})
        if len({it['name'] for it in self.items}) != len(self.items):
            raise ValueError('item names must be unique')
        self.context = context
        self.closing_instruction = closing_instruction
        self.status = {it['name']: {'status': 'not_yet'} for it in self.items}
        self.user_turns = 0
        self.item_turns = {it['name']: 0 for it in self.items}   # user turns spent on each item
        self.closing_spoken = False
        self.on_update = None      # called after every status update

    # ------------------------------------------------------------ state
    def answers(self):
        return {n: s['value'] for n, s in self.status.items() if s['status'] == 'answered'}

    def finished(self):
        """Names of all finished items (answered questions, done chats / instructions)."""
        return [n for n, s in self.status.items() if s['status'] in DONE]

    def note_user_turn(self):
        """Call once per user utterance, before extraction: counts it for the current item."""
        self.user_turns += 1
        it = self.next_item()
        if it:
            self.item_turns[it['name']] += 1

    def missing(self):
        return [it['name'] for it in self.items
                if it['required'] and self.status[it['name']]['status'] not in DONE]

    def complete(self):
        return not self.missing()

    def next_item(self):
        for it in self.items:
            if self.status[it['name']]['status'] not in DONE:
                return it
        return None

    def wants_image(self):
        """True if the item being worked on (next one) uses the camera image."""
        it = self.next_item()
        return bool(it and it['image'] and not self.complete())

    # ------------------------------------------------------------ extraction
    def extraction_schema(self):
        props = {}
        for it in self.items:
            fields = {'status': {'type': 'string', 'enum': list(TYPES[it['type']])},
                      'note': {'type': 'string'}}
            if it['type'] == 'question':
                fields['value'] = it['schema']
            props[it['name']] = {'type': 'object', 'properties': fields,
                                 'required': ['status']}
        return {'type': 'object', 'properties': props, 'required': list(props)}

    def extraction_prompt(self, transcript):
        items = '\n'.join(f'- {it["name"]} [{it["type"]}]: {it["description"]}'
                          + ('' if it['type'] == 'question' else f' (done_when: {it["done_when"]})')
                          + (' (the attached camera image may show the answer)'
                             if it['image'] else '') for it in self.items)
        return (f'Items:\n{items}\n\nConversation so far (most recent last):\n{transcript}\n\n'
                f'Previous status: {json.dumps(self.status, ensure_ascii=False)}\n\n'
                'Return the updated status of every item.')

    def update(self, out):
        """Apply an extraction result; returns the names whose status changed."""
        changed = []
        for it in self.items:
            name = it['name']
            new = out.get(name) if isinstance(out, dict) else None
            if it['type'] != 'question' and not isinstance(new, dict):
                new = {'status': 'not_yet'}    # still lets max_turns end a chat
            if not isinstance(new, dict) or new.get('status') not in TYPES[it['type']]:
                continue
            entry = {'status': new['status']}
            if new.get('note'):
                entry['note'] = str(new['note'])
            if it['type'] != 'question':
                turns = self.item_turns[name]
                if entry['status'] == 'done' and turns < it['min_turns']:
                    entry = {'status': 'not_yet'}      # too early to call it done
                elif entry['status'] != 'done' and it['max_turns'] and turns >= it['max_turns']:
                    entry = {'status': 'done', 'note': 'max_turns reached'}
            elif entry['status'] == 'answered':
                if 'value' not in new or new['value'] in ('', None):
                    entry = {'status': 'unclear', 'note': 'answered without a value'}
                else:
                    err = validation_error(new['value'], it['schema'])
                    if err:
                        entry = {'status': 'unclear', 'note': f'invalid value: {err}'}
                    else:
                        entry['value'] = new['value']
            old = self.status[name]
            if old['status'] in DONE and entry['status'] in ('not_yet', 'unclear'):
                continue   # never lose an answer to a sloppy extraction
            if entry != old:
                self.status[name] = entry
                changed.append(name)
        return changed

    # ------------------------------------------------------------ reply steering
    def prompt_section(self):
        lines = ['## Conversation goals',
                 'While talking naturally, find out the items below. Small talk is welcome: '
                 'first respond to what the user just said, in character, then steer gently. '
                 'Work on at most one item per reply, in the listed order. Do not sound like a '
                 'form or list several questions. Never invent the user\'s answers.']
        if self.context:
            lines.append(f'Context: {self.context}')
        lines.append('Items:')
        for i, it in enumerate(self.items, 1):
            st = self.status[it['name']]
            tag = '' if it['type'] == 'question' else f'[{it["type"]}] '
            desc = f'{i}. {tag}{it["description"]} -> {st["status"]}'
            if 'value' in st:
                desc += f' (value: {json.dumps(st["value"], ensure_ascii=False)})'
            if it['image']:
                desc += '\n   camera: an image from the robot\'s camera is attached to this turn'
            if it['instruction']:
                desc += f'\n   how: {it["instruction"]}'
            lines.append(desc)
        if self.complete():
            lines.append('All items are finished. In this reply: '
                         + (self.closing_instruction or 'thank the user and wrap up.')
                         + ' Do not ask further questions.')
            return '\n'.join(lines)
        it = self.next_item()
        st = self.status[it['name']]
        if st['status'] == 'unclear' and it['type'] == 'question':
            lines.append(f'The user\'s last reply about "{it["description"]}" was odd or '
                         f'unusable ({st.get("note", "")}). React to it in character, then ask '
                         'again in different words.')
        elif it['type'] == 'chat':
            n, mx = self.item_turns[it['name']], it['max_turns']
            lines.append(f'Next item is a chat: just talk with the user about "{it["description"]}" '
                         'like a friend; ask nothing else and no form-like questions. It ends when: '
                         f'{it["done_when"]}. Keep each reply short and invite the user to talk.')
            if mx and n >= mx - 1:
                lines.append('This is the last reply on this topic: wrap it up and lead on.')
            elif it['min_turns'] and n < it['min_turns']:
                lines.append('Keep this topic going; do not wrap it up yet.')
        elif it['type'] == 'instruct':
            if st['status'] == 'unclear':
                lines.append(f'The user did not follow the instruction "{it["description"]}" '
                             f'({st.get("note", "")}). React in character and explain it again '
                             'more simply or politely.')
            else:
                lines.append(f'Next item is an instruction: tell the user clearly (one or two '
                             f'sentences) to: {it["description"]}. Then wait. It is finished when: '
                             f'{it["done_when"]}. If it was already given, check whether they did it.')
            if it['image']:
                lines.append('Use the attached camera image to see whether they did it.')
        elif st['status'] == 'no_preference':
            lines.append(f'The user has no preference for "{it["description"]}". Follow its '
                         '"how" instruction (e.g. make concrete suggestions) and let them choose.')
        else:
            if it['image']:
                lines.append('For the next item, look at the attached camera image (what the '
                             'robot sees right now) and use it in your reply, e.g. comment on '
                             'what you see or confirm it with the user. If nothing relevant is '
                             'visible, just ask normally. Do not describe the image in detail.')
            lines.append(f'Next item: "{it["description"]}". If the user is in the middle of '
                         'small talk, answer that first and bring the item up naturally, '
                         'possibly in a later reply.')
        return '\n'.join(lines)
