from setuptools import find_packages, setup

package_name = 'adaptive_dwa_benchmark'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'numpy', 'matplotlib', 'scipy'],
    zip_safe=True,
    maintainer='Course project',
    maintainer_email='course@example.com',
    description='Offline grid benchmark for the adaptive DWA course project',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'run_benchmark = adaptive_dwa_benchmark.run_benchmark:main',
        ],
    },
)
