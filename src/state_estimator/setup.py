from pathlib import Path
from setuptools import find_packages, setup

package_name = 'state_estimator'
project_root = Path(__file__).resolve().parents[2]
packages = find_packages(exclude=['test']) + ['utils', 'utils.linear_algebra']

setup(
    name=package_name,
    version='0.0.0',
    packages=packages,
    package_dir={'utils': str(project_root / 'utils')},
    py_modules=['kalman_filter_node'],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jefhxmn',
    maintainer_email='emanueljeferson@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'state_estimator_node = kalman_filter_node:main'
        ],
    },
)
