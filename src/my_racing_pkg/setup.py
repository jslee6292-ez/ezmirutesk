from setuptools import find_packages, setup

package_name = 'my_racing_pkg'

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
    maintainer='ez',
    maintainer_email='ez@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            # 1. Wall Follow 실행 명령어
            'wall_follow = my_racing_pkg.wall_follow:main',
            
            # 2. Gap Follow 실행 명령어
            'gap_follow = my_racing_pkg.gap_follow:main',
        ],
    },
)
