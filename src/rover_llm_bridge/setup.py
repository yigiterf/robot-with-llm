from setuptools import find_packages, setup

package_name = 'rover_llm_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ferhat Yigiter',
    maintainer_email='yigiterf@users.noreply.github.com',
    description='Dogal dil komutlarini local bir LLM uzerinden robot komutuna ceviren kopru',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'llm_chat_node = rover_llm_bridge.llm_chat_node:main',
        ],
    },
)
