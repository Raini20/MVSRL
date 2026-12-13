from setuptools import find_packages, setup

package_name = 'vs_common'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config',
            ['config/feature_reference.png', 'config/feature_corners.yaml',
             'config/gazebo_gui.config']),
        ('share/' + package_name + '/launch', ['launch/vs.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Merle Rehpenn',
    maintainer_email='root@todo.todo',
    description='Gemeinsame Bildverarbeitung für IBVS und PBVS (Variante KL)',
    license='BSD-3-Clause',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'run_experiment = vs_common.experiment:main',
            'evaluate = vs_common.evaluate:main',
            'disturb = vs_common.disturb:main',
            'robustness = vs_common.robustness:main',
            'timing = vs_common.timing:main',
            'gz_trajectory = vs_common.gz_trajectory:main',
            'viewer = vs_common.viewer:main',
        ],
    },
)
