"""Print a .repos file with every branch and tag replaced by its current commit.

The result is both the input of `vcs import` and part of a cache key, so a cached build always
belongs to exactly these commits.
"""

import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

import yaml


def pin(repo):
    version = str(repo['version'])
    # Use the full names, `main` alone also matches a branch called `someone/main`. The name
    # with `^{}` is the commit of an annotated tag, without it is the tag object.
    names = [f'refs/heads/{version}', f'refs/tags/{version}^{{}}', f'refs/tags/{version}']
    output = subprocess.run(
        ['git', 'ls-remote', repo['url'], *names],
        check=True, capture_output=True, text=True,
    ).stdout
    commits = {name: commit for commit, name in map(str.split, output.splitlines())}
    # A version that is not a branch or a tag is already a commit.
    return {**repo, 'version': next((commits[n] for n in names if n in commits), version)}


with open(sys.argv[1]) as repos_file:
    repos = yaml.safe_load(repos_file)['repositories']
with ThreadPoolExecutor() as pool:
    pinned = dict(zip(repos, pool.map(pin, repos.values())))
yaml.safe_dump({'repositories': pinned}, sys.stdout)
