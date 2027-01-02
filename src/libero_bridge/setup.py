from setuptools import setup

setup(
    name='libero_bridge',
    version='0.1.0',
    packages=['libero_bridge'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/libero_bridge']),
        ('share/libero_bridge', ['package.xml', 'init_positions.json']),
        ('share/libero_bridge/sim', ['sim/libero_sim.py']),
        ('share/libero_bridge/launch', ['launch/libero.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='maintainer',
    maintainer_email='maintainer@example.com',
    description='LIBERO basket tasks behind the interfaces of docs/CONTRACT.md',
    license='MIT',
    entry_points={'console_scripts': [
        'bridge = libero_bridge.server:main',
        'experiment = libero_bridge.experiment:main',
        'scripted = libero_bridge.scripted:main',
        'summary = libero_bridge.summary:main',
        'pro_check = libero_bridge.pro:main',
    ]},
)
