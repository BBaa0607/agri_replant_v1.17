from setuptools import find_packages, setup


package_name = "agri_replant_pipeline"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="bb88",
    maintainer_email="1852616424@qq.com",
    description="End-to-end agri-replant route pipeline.",
    license="Apache-2.0",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "run_pipeline = agri_replant_pipeline.cli:main",
            "mission_pipeline_node = agri_replant_pipeline.pipeline_node:main",
        ],
    },
)
