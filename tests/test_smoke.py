"""Smoke test: the package, motor SDK, kinematics and viewer import."""


def test_package_imports():
    import hivelab  # noqa: F401


def test_motor_sdk_imports():
    import motorbridge  # noqa: F401


def test_kinematics_imports():
    import pinocchio  # noqa: F401


def test_viewer_imports():
    import meshcat  # noqa: F401
