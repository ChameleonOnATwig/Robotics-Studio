from setuptools import find_packages, setup

package_name = 'digirunner_ui'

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
    maintainer='twig',
    maintainer_email='mas2660@columbia.edu',
    description='Touchscreen face and Start/Stop button for the /walk action',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'screen_ui_node = digirunner_ui.screen_ui_node:main',
        ],
    },
)
