import os
from glob import glob

from setuptools import setup

package_name = "kourobo2027_rl_nav"


def model_files():
    """models/<name>/{policy.onnx,nav_spec.json} -> share/kourobo2027_rl_nav/models/<name>/"""
    out = []
    for d in sorted(glob("models/*/")):
        files = [f for f in glob(os.path.join(d, "*")) if os.path.isfile(f)]
        if files:
            out.append((os.path.join("share", package_name, d.rstrip("/")), files))
    return out


setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ] + model_files(),
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="robot-sim-unity",
    maintainer_email="noreply@example.com",
    description="Reinforcement-learned go-to-pose controller for Kourobo 2027",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "rl_nav_node = kourobo2027_rl_nav.rl_nav_node:main",
            "goal_sequence = kourobo2027_rl_nav.goal_sequence:main",
            "record_localization = kourobo2027_rl_nav.record_localization:main",
        ],
    },
)
