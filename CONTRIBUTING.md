# Contributing

ORBIT ROS is a research prototype. Bug reports, questions and small, focused
pull requests are welcome.

## Set up

1. Install Python 3.10 or later. Webots R2027a is needed only for live runs.
2. Install the dependencies: `python -m pip install -r requirements.txt`
3. Run the tests that need no simulator: `python -m pytest -m "not live" -q`

## Pull requests

- Keep each pull request to one change and explain why it is needed.
- Add or update a test when behaviour changes.
- Do not weaken safety checks or detection thresholds to make a task pass.
- Report only results you ran, with the Webots version and the log or result
  folder. State failures as well as successes.
- Never commit `.env` files or API keys.

Contributions are accepted under the [MIT Licence](LICENSE).
