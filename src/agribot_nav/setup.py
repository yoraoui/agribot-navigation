from glob import glob
from setuptools import setup

setup(
    name='agribot_nav', version='1.0.0', packages=['agribot_nav'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/agribot_nav']),
                ('share/agribot_nav', ['package.xml']), ('share/agribot_nav/launch', glob('launch/*.py'))],
    install_requires=['setuptools'], zip_safe=True, maintainer='yoraoui', maintainer_email='yoraoui@users.noreply.github.com',
    description='Navigation multimodale avec des modèles pré-entraînés', license='À définir',
    entry_points={'console_scripts': ['aller = agribot_nav.naviguer:main', 'carte = agribot_nav.carte:main',
                                      'evaluer = agribot_nav.evaluer:main', 'figures = agribot_nav.figures:main']})
