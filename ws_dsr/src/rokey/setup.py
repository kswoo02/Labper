from setuptools import find_packages, setup

package_name = 'rokey'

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
    maintainer='BL',
    maintainer_email='mail@mail.com',
    description='TODO: Package description',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'pour_move = rokey.pour_move:main',
            'lid_close = rokey.lid_close:main',
            'shake_move = rokey.shake_move:main',
            'full_process2 = rokey.full_process2:main',
            'full_fast = rokey.full_fast:main',
            'web_runner = rokey.web_runner:main',
            'pour_unit = rokey.pour_unit:main',
            'weigh_lift = rokey.weigh_lift:main',
            'tilt_probe = rokey.tilt_probe:main',
            'pour_target = rokey.pour_target:main',
        ],
    },
)
