import pytest

import llm_extract


@pytest.fixture(autouse=True)
def no_llm(monkeypatch):
    """Unit tests never call the LLM: the router says 'one element', any other request is an error."""
    def refuse(*args):
        raise AssertionError("a unit test called the LLM")
    monkeypatch.setattr(llm_extract, "route", lambda text: {"kind": "fourbar", "also": [], "compare": False})
    monkeypatch.setattr(llm_extract, "_chat", refuse)
