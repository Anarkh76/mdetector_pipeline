from setuptools import setup


package_name = 'static_map_accumulator'

setup(
    name=package_name,
    version='0.2.0',
    packages=[package_name],
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
        (
            'share/' + package_name + '/config',
            ['config/static_map_accumulator.yaml'],
        ),
        (
            'share/' + package_name + '/launch',
            ['launch/static_map_accumulator.launch.py'],
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='advance',
    maintainer_email='advance@localhost',
    description='Vectorised voxel static-map accumulator for M-detector',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'static_map_accumulator = '
            'static_map_accumulator.accumulator_node:main',
        ],
    },
)
