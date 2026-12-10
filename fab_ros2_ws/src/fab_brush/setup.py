from setuptools import find_packages, setup

package_name = 'fab_brush'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mcmeny',
    maintainer_email='minu.adefris@gmail.com',
    description='Finger-as-a-brush: turns finger-drawn strokes into paths for the fab_sim car.',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'brush_node = fab_brush.brush_node:main',
            'drive_drawn_path = fab_brush.drive_drawn_path:main',
            'path_builder = fab_brush.path_builder:main',
        ],
    },
)
