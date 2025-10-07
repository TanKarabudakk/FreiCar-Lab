[![Review Assignment Due Date](https://classroom.github.com/assets/deadline-readme-button-22041afd0340ce965d47ae6ef1cefeee28c7c493a6346c4f15d667ab976d596c.svg)](https://classroom.github.com/a/Rswzyw6t)
# Winter 2024/25 - Milestone 4 - Real World Planning and Navigation

This repository contains milestone 4 for the FreiCAR class taught in the winter semester 2024/25.

Please clone this repository to `~/freicar/freicar_docker/freicar_ws/src` (path given outside of the docker image).
For details on both packages in this repository, please refer to their respective README files.

## Development

Please note that this code follows the Google Style Guide accessible at: https://google.github.io/styleguide/cppguide.html

For your convenience, we have added several formatting and static code checks. Using them is totally optional.
These checks are run automatically whenever you commit to your repository by using githooks.
In particular, we use the tool `pre-commit` (https://pre-commit.com/).
You can install them by following these steps:
1. Install python dependencies: `pip install -r requirements.txt`
2. Install [pre-commit](https://pre-commit.com/) githook scripts: `pre-commit install`
3. Update [pre-commit]: `pre-commit autoupdate`

You can manually run the checks on all files using `pre-commit run --all-files`.

To skip the checks, use the `--no-verify` flag when committing.

For various settings, see the respective configuration files of the tools: `.clang-format`, `CPPLINT.cfg`,
and `pyproject.toml`.
