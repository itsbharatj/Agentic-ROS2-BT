from setuptools import find_packages, setup

setup(
    name='agentic_web',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    package_data={'agentic_web': ['static/*']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/agentic_web']),
        ('share/agentic_web', ['package.xml', 'README.md']),
        ('bin', ['scripts/agentic-web', 'scripts/agentic-logs']),  # on PATH once the workspace is sourced
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='maintainer',
    maintainer_email='maintainer@example.com',
    description='Web console, JSON API, digests and command line for the experiment logs',
    license='MIT',
    entry_points={'console_scripts': [
        'agentic-web = agentic_web.web:main',
        'agentic-logs = agentic_web.cli:main',
        'bt_video = agentic_web.bt_video:main',
    ]},
)
