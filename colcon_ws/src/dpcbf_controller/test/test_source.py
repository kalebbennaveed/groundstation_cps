"""Detect any change to the authoritative numerical implementation."""
import hashlib
import ast
import json
from pathlib import Path


def test_vendored_numerics_match_source_hashes():
    package = Path(__file__).resolve().parents[1]
    manifest = json.loads((package/'core_source.json').read_text())
    for name, hashes in manifest['files'].items():
        raw = (package/'dpcbf_controller'/name).read_bytes()
        assert hashlib.sha256(raw).hexdigest() == hashes['vendored_sha256'], name
        assert raw.startswith(b'from __future__ import annotations\n')
        source = raw.split(b'\n', 1)[1]
        for change in reversed(hashes.get('host_admission_patch', [])):
            before, after = change['source'].encode(), change['adapted'].encode()
            assert source.count(after) == 1, name
            source = source.replace(after, before)
        assert hashlib.sha256(source).hexdigest() == hashes['source_sha256'], name


def test_scenario_definitions_are_unchanged_from_original_script():
    package = Path(__file__).resolve().parents[1]
    manifest = json.loads((package/'scenario_source.json').read_text())
    raw = (package/'dpcbf_controller/scenario.py').read_bytes()
    assert hashlib.sha256(raw).hexdigest() == manifest['vendored_sha256']
    lines = raw.decode().splitlines(keepends=True)
    found = set()
    for node in ast.parse(raw).body:
        if getattr(node, 'name', None) in manifest['definitions']:
            start = min([node.lineno]+[d.lineno for d in getattr(node, 'decorator_list', [])])
            definition = ''.join(lines[start-1:node.end_lineno])
            assert hashlib.sha256(definition.encode()).hexdigest() == manifest['definitions'][node.name]
            found.add(node.name)
    assert found == set(manifest['definitions'])
