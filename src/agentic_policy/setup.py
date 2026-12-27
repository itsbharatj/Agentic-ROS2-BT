from setuptools import find_packages, setup

setup(
    name='agentic_policy',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/agentic_policy']),
        ('share/agentic_policy', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='maintainer',
    maintainer_email='maintainer@example.com',
    description='VLM policies, planner, experiment runner and report',
    license='MIT',
    entry_points={'console_scripts': [
        'experiment = agentic_policy.experiment:main',
        'report = agentic_policy.report:main',
        'stress = agentic_policy.stress.runner:main',
        'stress_report = agentic_policy.stress.report:main',
        'checker_study = agentic_policy.stress.defects:main',
        'stress_check_sim = agentic_policy.stress.check_sim:main',
        'approve = agentic_policy.stress.gate:main',
        'record_video = agentic_policy.video:main',
        'measure_localisation = agentic_policy.measure:main',
    ]},
)
