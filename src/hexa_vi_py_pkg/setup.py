from setuptools import find_packages, setup

package_name = 'hexa_vi_py_pkg'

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
    maintainer='robotic',
    maintainer_email='maintainer@example.invalid',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            "websocket_server = hexa_vi_py_pkg.websocket_server:main",
            "gaid_analysis = hexa_vi_py_pkg.gaid_analysis:main"
        ],
    },
)
