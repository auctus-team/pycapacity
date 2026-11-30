# Installation

All you need to do to install it is:
```
pip install pycapacity
```
And include it to your python project
```python
import pycapacity.robot 
# and/or
import pycapacity.human 
# and/or
import pycapacity.algorithms 
# and/or
import pycapacity.visual 
```

Other way to install the code is by installing it directly from the git repo:
```
pip install git+https://github.com/auctus-team/pycapacity.git
```

### Installing from source

In order to install the package from source clone the git repository 
```sh
git clone https://github.com/auctus-team/pycapacity.git
```
and install it using 
```sh
cd pycapacity
pip install -e .
```
then you can import the `pycapacity` package as usual in your applications.

Furthermore if installing from source you can run all the unit tests in order to verify that the installation went well
```sh
pytest tests/*
```

### Optional: compiled backend (C++)

The optional package `pycapacity-cpp` (folder `cpp/` of the repository) runs the polytope algorithms in C++ (6 to 47 times faster on the robot and human polytopes we timed) with the same API: `pycapacity` uses it automatically once it is installed. With conda, from the repository folder:
```sh
conda env create -f cpp/environment.yml
conda activate pycapacity
```
or, with a C++ compiler and CMake available, `pip install ./cpp`. See the [compiled backend page](https://auctus-team.github.io/pycapacity/backend.html) for details and timings.
