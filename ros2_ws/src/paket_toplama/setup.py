from setuptools import find_packages, setup

package_name = 'paket_toplama'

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
    maintainer='kerem',
    maintainer_email='kerem@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            "kurye_kontrol = paket_toplama.kurye_kontrol:main",
            "paket_uretici = paket_toplama.paket_uretici:main",
        ],
    },
)
