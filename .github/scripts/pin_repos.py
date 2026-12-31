"""Print a .repos file with every branch and tag replaced by its current commit.

The result is both the input of `vcs import` and part of a cache key, so a cached build always
belongs to exactly these commits.
"""

import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

import yaml


def pin(repo):
    refs = subprocess.run(
        ['git', 'ls-remote', '--heads', '--tags', repo['url'], repo['version']],
        check=True, capture_output=True, text=True,
    ).stdout.split()
    # A version that is not a branch or a tag is already a commit.
    return {**repo, 'version': refs[0] if refs else repo['version']}


with open(sys.argv[1]) as repos_file:
    repos = yaml.safe_load(repos_file)['repositories']
with ThreadPoolExecutor() as pool:
    pinned = dict(zip(repos, pool.map(pin, repos.values())))
yaml.safe_dump({'repositories': pinned}, sys.stdout)
