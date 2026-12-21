"""The suite's marker for its slow tests: those over a minute on a CI runner run in the full run; a pull request
runs `pytest -m "not slow"` (.github/workflows/ci.yml)."""


def pytest_configure(config):
    config.addinivalue_line("markers", "slow: over a minute on a CI runner, left to the full run")
