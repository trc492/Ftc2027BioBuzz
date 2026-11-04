# Git Release Recipes (dev / main / competition tags)

Example tag name used below: `TuringLeague1`. Replace it with the competition name.

## Rules

- Do all work on `dev`. Never commit directly to `main`.
- `main` only moves by fast-forwarding to `dev`, so the two never diverge.
- Snapshot each competition with an annotated **tag**, not a branch. A tag can't move by accident.
- Before releasing, make sure submodule (trclib/ftclib) commits referenced by `dev` are pushed:
  `git submodule foreach git status -sb` should show nothing "ahead".

---

## 1. Sync dev changes to main

1. Make sure `dev` and `main` are both in sync with GitHub:
   ```
   git checkout dev
   git pull
   git checkout main
   git pull
   ```
2. `git checkout main`
3. `git merge --ff-only dev`
4. `git push origin main`

`main` now points at exactly the same commit as `dev`. Nothing is "ahead".

If step 3 refuses ("Not possible to fast-forward"), someone committed to `main`.
Merge `main` into `dev`, push `dev`, then redo from step 2:
```
git checkout dev
git merge main
git push origin dev
```

Optional one-time alias that does all of section 1 (run it from anywhere):
```
git config --global alias.release "!git checkout dev && git pull && git checkout main && git pull && git merge --ff-only dev && git push origin main"
```
Then just: `git release`

---

## 2. Tag a commit as a release

1. `git tag -a TuringLeague1 -m "TuringLeague1 release" main`
2. `git push origin TuringLeague1`

`-a` makes an annotated tag (stores who, when, and the message).

---

## 3. Add a commit to an existing tag (e.g., trace logs after the meet)

 1. `git fetch --tags --force`
    (makes local tags match GitHub; `--force` updates a tag that was moved elsewhere)
 2. `git checkout -b fix-TuringLeague1 TuringLeague1`
 3. Make the changes (e.g., add trace logs)
 4. `git add <files>`
 5. `git commit -m "Added Turing League 1 trace logs"`
 6. `git tag -f -a TuringLeague1 -m "TuringLeague1 release" HEAD`
    (force-moves the tag to the new commit)
 7. `git push -f origin TuringLeague1`
 8. `git checkout main`
 9. `git pull`
10. `git merge fix-TuringLeague1`
11. `git push origin main`
12. `git branch -d fix-TuringLeague1`
    (if it says "not fully merged", use `-D`; the tag still holds the commit)
13. `git checkout dev`
14. `git pull`
15. `git merge main`
16. `git push origin dev`

Note: other computers that already have the tag keep the OLD one until they run
`git fetch --tags --force`.

---

## 4. Get back to a release

- `git checkout TuringLeague1`
  Read-only snapshot ("detached HEAD"). Commits made here aren't on any branch.
- To change it, branch first: `git checkout -b fix-TuringLeague1 TuringLeague1`
- Return to work: `git checkout dev`

---

## 5. List tags

```
git tag                        all tags
git tag -l "Turing*"           tags matching a pattern
git tag -n                     tags with the first line of their messages
git ls-remote --tags origin    tags on GitHub (including ones not fetched)
```
On GitHub: branch dropdown -> **Tags** tab, or `github.com/<owner>/<repo>/tags`.

---

## 6. Convert an existing competition branch into a tag

Use full ref names so the branch and tag names aren't ambiguous:
```
git tag -a TuringLeague1 -m "TuringLeague1 release" refs/heads/TuringLeague1
git push origin refs/tags/TuringLeague1
git branch -D TuringLeague1
git push origin --delete refs/heads/TuringLeague1
```
Before deleting, make sure nobody has commits on that branch they still need.

---

## 7. Fix "main is 1 commit ahead of dev" (after a GitHub PR merge)

GitHub's PR merge buttons never fast-forward; "Create a merge commit" leaves an extra commit on `main`.
Fast-forward `dev` to it:
```
git checkout dev
git pull
git fetch origin
git merge --ff-only origin/main
git push origin dev
```
If you do use PRs from `dev` to `main`, merge them with **Create a merge commit**
(not squash or rebase), and run the commands above after every PR.
