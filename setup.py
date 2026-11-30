#! /usr/bin/python3
import setuptools

with open("README.md", "r") as fh:
    long_description = fh.read()

setuptools.setup(
    name='pycapacity',
    version='3.0.0',
    author='Antun Skuric',
    author_email='antun.skuric@inria.fr',
    description='A real-time task space capacity calculation module for robotic manipulators and human musculoskeletal models',
    long_description=long_description, #'A Real-time capable robot capacity calculation module', 
    long_description_content_type="text/markdown",
    url='https://github.com/auctus-team/pycapacity',
    license='MIT',
    packages = ['pycapacity'],
    install_requires=['numpy','scipy','highspy','matplotlib'],
    extras_require={
        # optional compiled backend: pip install pycapacity[fast]
        'fast': ['pycapacity-cpp>=0.1'],
        # GLPK through cvxopt: faster for small LPs, used instead of HiGHS when installed;
        # also needed for human.torque_to_muscle_force(..., options="qp")
        'cvxopt': ['cvxopt>=1.2.6'],
    },
    classifiers=[
        "Programming Language :: Python :: 3",
        "License :: OSI Approved :: MIT License",
        "Operating System :: OS Independent",
        "Framework :: Robot Framework",
        "Framework :: Robot Framework :: Library",
        "Framework :: Robot Framework :: Tool"
    ],
)