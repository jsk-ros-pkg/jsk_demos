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

STATUSES = ('answered', 'no_preference', 'unclear', 'not_yet')
NAME_RE = re.compile(r'^[a-zA-Z_][a-zA-Z0-9_]{0,63}$')

EXTRACT_SYSTEM = (
    'You track what a robot has learned from a user in a spoken conversation '
    '(speech recognition text, may contain recognition errors). For every item decide:\n'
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
            self.items.append({'name': name, 'description': it.get('description', name),
                               'schema': schema, 'instruction': it.get('instruction', ''),
                               'required': bool(it.get('required', True))})
        if len({it['name'] for it in self.items}) != len(self.items):
            raise ValueError('item names must be unique')
        self.context = context
        self.closing_instruction = closing_instruction
        self.status = {it['name']: {'status': 'not_yet'} for it in self.items}
        self.user_turns = 0
        self.closing_spoken = False
        self.on_update = None      # called after every status update

    # ------------------------------------------------------------ state
    def answers(self):
        return {n: s['value'] for n, s in self.status.items() if s['status'] == 'answered'}

    def missing(self):
        return [it['name'] for it in self.items
                if it['required'] and self.status[it['name']]['status'] != 'answered']

    def complete(self):
        return not self.missing()

    def next_item(self):
        for it in self.items:
            if self.status[it['name']]['status'] != 'answered':
                return it
        return None

    # ------------------------------------------------------------ extraction
    def extraction_schema(self):
        props = {}
        for it in self.items:
            props[it['name']] = {
                'type': 'object',
                'properties': {'status': {'type': 'string', 'enum': list(STATUSES)},
                               'value': it['schema'],
                               'note': {'type': 'string'}},
                'required': ['status']}
        return {'type': 'object', 'properties': props, 'required': list(props)}

    def extraction_prompt(self, transcript):
        items = '\n'.join(f'- {it["name"]}: {it["description"]}' for it in self.items)
        return (f'Items:\n{items}\n\nConversation so far (most recent last):\n{transcript}\n\n'
                f'Previous status: {json.dumps(self.status, ensure_ascii=False)}\n\n'
                'Return the updated status of every item.')

    def update(self, out):
        """Apply an extraction result; returns the names whose status changed."""
        changed = []
        for it in self.items:
            name = it['name']
            new = out.get(name) if isinstance(out, dict) else None
            if not isinstance(new, dict) or new.get('status') not in STATUSES:
                continue
            entry = {'status': new['status']}
            if new.get('note'):
                entry['note'] = str(new['note'])
            if entry['status'] == 'answered':
                if 'value' not in new or new['value'] in ('', None):
                    entry = {'status': 'unclear', 'note': 'answered without a value'}
                else:
                    err = validation_error(new['value'], it['schema'])
                    if err:
                        entry = {'status': 'unclear', 'note': f'invalid value: {err}'}
                    else:
                        entry['value'] = new['value']
            old = self.status[name]
            if old['status'] == 'answered' and entry['status'] in ('not_yet', 'unclear') \
                    and 'value' in old:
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
            desc = f'{i}. {it["description"]} -> {st["status"]}'
            if 'value' in st:
                desc += f' (value: {json.dumps(st["value"], ensure_ascii=False)})'
            if it['instruction']:
                desc += f'\n   how: {it["instruction"]}'
            lines.append(desc)
        if self.complete():
            lines.append('All information is collected. In this reply: '
                         + (self.closing_instruction or 'thank the user and wrap up.')
                         + ' Do not ask further questions.')
            return '\n'.join(lines)
        it = self.next_item()
        st = self.status[it['name']]
        if st['status'] == 'unclear':
            lines.append(f'The user\'s last reply about "{it["description"]}" was odd or '
                         f'unusable ({st.get("note", "")}). React to it in character, then ask '
                         'again in different words.')
        elif st['status'] == 'no_preference':
            lines.append(f'The user has no preference for "{it["description"]}". Follow its '
                         '"how" instruction (e.g. make concrete suggestions) and let them choose.')
        else:
            lines.append(f'Next item: "{it["description"]}". If the user is in the middle of '
                         'small talk, answer that first and bring the item up naturally, '
                         'possibly in a later reply.')
        return '\n'.join(lines)
