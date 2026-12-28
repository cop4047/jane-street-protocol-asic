"""The random boards of tb/fuzz.py on the golden model.  tb/test_random.py plays them on the RTL."""
import os
import random
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tb"))
import fuzz  # noqa: E402
from board import run_on_model  # noqa: E402

BOARDS = int(os.environ.get("FUZZ_BOARDS", "60"))


@pytest.mark.parametrize("part", range(4))
def test_random_boards(part):
    failures = [f for f in (fuzz.play(seed)[2] for seed in range(part, BOARDS, 4)) if f]
    assert not failures, "\n".join(failures)


def test_a_seed_always_gives_the_same_board():
    (a, text_a, x), (b, text_b, y) = fuzz.draw(5), fuzz.draw(5)
    assert (a, text_a, x.words, x.idle) == (b, text_b, y.words, y.idle)
    assert text_a != fuzz.draw(6)[1]


def test_random_boards_notice_broken_programs():
    """One instruction of each program is replaced by a nop.  Not every board needs every instruction, but most of them do."""
    noticed = 0
    for seed in range(24):
        board = fuzz.draw(seed)[2]
        rng = random.Random(seed)
        words = [list(w) for w in board.words]
        t = rng.choice([t for t in range(2) if words[t]])
        words[t][rng.randrange(len(words[t]))] = 0
        board.limit = 40_000
        try:
            run_on_model(board, words)
        except Exception:                      # an assertion, or a device that got something it cannot make sense of
            noticed += 1
    assert noticed >= 12
