from setuptools import setup

package_name = "ros2_architecture_demo"
setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/demo.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Thomas THELLIEZ",
    maintainer_email="1824542+thomasthelliez@users.noreply.github.com",
    description="Three-node teaching graph with explicit freshness and failure behavior",
    license="MIT",
    entry_points={"console_scripts": [
        "proposal_source = ros2_architecture_demo.nodes:source_main",
        "proposal_guard = ros2_architecture_demo.nodes:guard_main",
        "decision_observer = ros2_architecture_demo.nodes:observer_main",
    ]},
)
