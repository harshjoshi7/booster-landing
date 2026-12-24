import pytest

from boosterlanding.validation import GROUPS


@pytest.mark.parametrize("group", list(GROUPS))
def test_group(group):
    bad = [c for c in GROUPS[group]() if not c["ok"]]
    assert not bad, bad
