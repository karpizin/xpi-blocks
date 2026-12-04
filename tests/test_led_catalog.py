"""The effects catalog lists exactly the effects the library has (marked done), one row each."""
import re
from pathlib import Path

from xpi_actuators.lib.led_effects import LedEffects

DOCS = Path(__file__).resolve().parents[1] / 'blocks' / 'actuators' / 'leds' / 'ws2812_effects'
ROW = re.compile(r'^\| `([a-z0-9_]+)` *\|.*\| *(✅|❌) *\|\s*$', re.M)


def _rows():
    return ROW.findall((DOCS / 'EFFECTS_CATALOG.md').read_text())


def test_every_effect_is_in_the_catalog_and_only_those_are_done():
    names = set(LedEffects.effect_names())
    done = {n for n, s in _rows() if s == '✅'}
    planned = {n for n, s in _rows() if s == '❌'}
    assert sorted(names - done) == [], 'effects missing from EFFECTS_CATALOG.md (or marked ❌)'
    assert sorted(done - names) == [], 'marked ✅ in EFFECTS_CATALOG.md but not in the library'
    assert not planned & names


def test_one_row_per_effect():
    text = (DOCS / 'EFFECTS_CATALOG.md').read_text()
    assert '||' not in text.replace('| :--- |', ''), 'two table rows on one line'
    ids = [n for n, _ in _rows()]
    assert len(ids) == len(set(ids)), 'an effect id is listed twice'


def test_readme_count_matches():
    count = len(LedEffects.effect_names())
    readme = (DOCS / 'README.md').read_text()
    assert f'**{count} effects**' in readme and f'**{count} lighting effects**' in readme
    groups = [int(n) for n in re.findall(r'\((\d+)\) \|', readme)]
    assert sum(groups) == count, 'the group table in README.md does not add up'
