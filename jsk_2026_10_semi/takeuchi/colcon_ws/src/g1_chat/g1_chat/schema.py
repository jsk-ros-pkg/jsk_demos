"""JSON schema helpers (used by gather.py)."""

import json

import jsonschema


def parse_schema(text):
    """Parse and sanity-check a JSON schema string ('' -> None)."""
    if not text or not text.strip():
        return None
    schema = json.loads(text)
    if not isinstance(schema, dict):
        raise ValueError('schema must be a JSON object')
    jsonschema.Draft202012Validator.check_schema(schema)
    return schema


def validation_error(instance, schema):
    """None if `instance` matches `schema`, else a short message."""
    try:
        jsonschema.validate(instance, schema)
    except jsonschema.ValidationError as e:
        where = '/'.join(str(p) for p in e.absolute_path)
        return f'{where + ": " if where else ""}{e.message}'
    return None
