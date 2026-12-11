"""Smoke test: the package and the motor SDK import."""


def test_package_imports():
    import hivelab  # noqa: F401


def test_motor_sdk_imports():
    import motorbridge  # noqa: F401
