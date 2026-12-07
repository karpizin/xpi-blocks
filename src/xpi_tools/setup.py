from setuptools import setup

package_name = 'xpi_tools'

setup(
    name=package_name,
    version='0.6.0',
    packages=[package_name, package_name + '.doctor'],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'textual'],
    zip_safe=True,
    maintainer='Viacheslav Karpizin',
    maintainer_email='viacheslav.karpizin@gmail.com',
    description='CLI Tools for XPI Blocks (monitor, xpi_doctor hardware check)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'xpi-top = xpi_tools.xpi_top:main',
            'xpi_doctor = xpi_tools.doctor.cli:main',
        ],
    },
)
