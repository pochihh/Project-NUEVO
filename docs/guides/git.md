# Git for NUEVO

[All tutorials](../README.md#tutorials) · [Arduino](../tutorials/02-arduino.md) · [Raspberry Pi](../tutorials/03-raspberry-pi.md) · [First ROS 2 program](../tutorials/05-first-ros2-program.md)

**Goal** — Keep your work on GitHub and move a tested change between your laptop and Pi.

A **fork** is your copy on GitHub. A **clone** is a working folder on one computer. Make one fork and clone it on each computer. Saving a file changes only that computer's copy.

## Create your fork once

1. Sign in to GitHub and open [Project NUEVO](https://github.com/pochihh/Project-NUEVO). Select **Fork** in the upper right.
2. Select your account as the owner, keep `Project-NUEVO` as the name and click **Create fork**. If you already have a fork, open it.
3. Check that your username appears before `/Project-NUEVO`. Select **Code → HTTPS** and copy the URL. A fork of a public project is public. Keep passwords, keys and private material out of commits.

## Clone your fork on each computer

Open a terminal on the computer that needs a copy. Use Git Bash on Windows. Check `git --version` and [install Git](https://git-scm.com/downloads) if needed. On the Pi, use the host terminal. Replace `YOUR-GITHUB-NAME` with your account name or paste your copied URL after `git clone`.

```sh
cd ~
git clone https://github.com/YOUR-GITHUB-NAME/Project-NUEVO.git
cd Project-NUEVO
git remote add upstream https://github.com/pochihh/Project-NUEVO.git
git remote -v
git status
```

- `origin` should point to **your fork**. This is where you push changes.
- `upstream` points to the original project. Adding it does not change your files.
- On a fresh clone, expect branch `main` and a clean working tree.

**Already have a folder?** Open it and check `git remote -v` and `git status` first. If `origin` already names your fork, keep using that clone. If `origin` points to `pochihh/Project-NUEVO` and there is no `upstream`, you can keep your edits and [configure your fork](https://docs.github.com/en/pull-requests/how-tos/work-with-forks/fork-a-repo). Create your fork first, then run these commands once with your username.

```sh
git remote rename origin upstream
git remote add origin https://github.com/YOUR-GITHUB-NAME/Project-NUEVO.git
git fetch origin
git remote -v
```

On `main`, run `git branch --set-upstream-to=origin/main main` after fetching so future pulls use your fork. If your remotes differ or the folder came from a ZIP, keep it intact and clone your fork in a separate folder.

## Save a change to GitHub

Work in one clone at a time. After [editing and testing `programs/main.py`](../tutorials/05-first-ros2-program.md#4-make-button-1-say-hello), open the project root on the computer where you edited the file. With [VS Code Remote - SSH](linux.md#connect-with-vs-code), your changes are on the Pi. Use a new **Pi terminal** in that window for Git.

1. If this is your first commit here, set your author name and email for this clone. Replace both examples. You can use your GitHub no-reply email.

   ```sh
   git config user.name "Your Name"
   git config user.email "you@example.com"
   ```

2. Inspect your edits. Press **q** to leave a long diff. Stage just the file you want to include and review everything staged for the next commit.

   ```sh
   git status
   git diff -- programs/main.py
   git add programs/main.py
   git diff --staged
   ```

3. If the staged changes are correct and you are on `main`, save a local commit, then send it to your fork.

   ```sh
   git commit -m "Greet the operator when button 1 is pressed"
   git push -u origin main
   git status
   ```

4. Refresh your fork on GitHub. Open `programs/main.py` on `main` and check for the change. Any edits you left unstaged remain local.

For an HTTPS push, use [GitHub authentication](https://docs.github.com/en/get-started/git-basics/about-remote-repositories). If Git prompts for a password, supply a personal access token scoped to your fork with write access to its contents. GitHub account passwords won't work. Keep tokens out of URLs and files. On shared robots, push from your own laptop and pull the public fork on the Pi.

## Pick up the change on the other computer

Stop your program before updating the Pi files. On the receiving computer, run `cd ~/Project-NUEVO`, then `git status`. Continue only on `main` with a clean working tree.

```sh
git pull --ff-only origin main
git log -1 --oneline
```

Compare the commit with the one on GitHub. Review the file before running it on hardware. If Git reports divergent branches or rejects a push, keep both copies and inspect `git status`. Avoid force-pushing or resetting your work.

## Temporary tests only

For a disposable test without a fork, clone the original into a separate directory. Switch to your own fork before starting project work.

```sh
git clone https://github.com/pochihh/Project-NUEVO.git Project-NUEVO-test
cd Project-NUEVO-test
```

Use this directory wherever a tutorial asks for `~/Project-NUEVO`.
