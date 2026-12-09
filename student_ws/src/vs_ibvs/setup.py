from setuptools import find_packages, setup

package_name = 'vs_ibvs'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Rainhard Wipp',
    maintainer_email='68600283+Raini20@users.noreply.github.com',
    description='Bildbasiertes Visual Servoing mit SIFT-Merkmalen (Variante KL)',
    license='BSD-3-Clause',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'servo_node = vs_ibvs.servo_node:main',
        ],
    },
)
