"""Every block README is linked from docs/BLOCKS_INDEX.md, so a new block cannot be left out."""
import glob
import os
import re

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
INDEX = os.path.join(REPO, 'docs', 'BLOCKS_INDEX.md')


def test_every_block_is_in_the_index():
    text = open(INDEX).read()
    linked = {os.path.normpath(os.path.join(os.path.dirname(INDEX), link))
              for link in re.findall(r'\]\(([^)#\s]+)', text)}
    readmes = glob.glob(os.path.join(REPO, 'blocks', '**', 'README.md'), recursive=True)
    assert len(readmes) > 100
    missing = sorted(os.path.relpath(r, REPO) for r in readmes if os.path.normpath(r) not in linked)
    assert not missing, f'add these blocks to docs/BLOCKS_INDEX.md: {missing}'
