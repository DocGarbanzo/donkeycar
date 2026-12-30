# Plan: review and merge PR #30 (car_yaml into dev)

## Status

- **Opened:** 2026-12-30.
- **Why:** PR DocGarbanzo/donkeycar#30 (`car_yaml` -> `dev`, "Build cars
  from car yaml files; central config; car loop analyzer") is the last
  step of the car yaml work. The user asked (2026-12-30): request a
  Copilot review, work on its feedback and iterate until Copilot has no
  open findings, then merge the PR, delete `car_yaml` and continue on
  `dev`. The user authorized the merge of #30 into `dev` of the fork
  DocGarbanzo/donkeycar. Never push or open anything on `autorope`.
- **Branch:** steps 1-4 run on `car_yaml` (pushed to `docgarbanzo`,
  which updates PR #30); steps 5-6 run on `dev`.
- **"Run the plan"** means: read this Status and "Read first", run the
  unchecked steps in order, check each off when its verification passed,
  commit each code change through the review and test gate, push to
  `docgarbanzo`, decide by the decision rules below without asking, and
  run to the end.
- **Decision rules:**
  - A Copilot finding is **fixed** when it names a real defect (wrong
    behaviour, crash, broken rule of `CLAUDE.md` or `~/.claude/CLAUDE.md`)
    in code, tests, docs or CI. Fix it test first (a test that fails
    before the fix), then the code.
  - A finding is **declined** when the code already does what it asks,
    when the change would contradict a decision of the user listed under
    Context, or when it asks for a change of the accepted loop graph
    drawing without a real defect. Reply in the thread with the reason
    (file:line, test name) and resolve it.
  - Every thread gets a reply that names the commit or the reason, and
    is then resolved.
  - **Copilot has approved** (Copilot never sends the GitHub state
    "APPROVED"; its reviews are "COMMENTED") when a Copilot review of
    the current head commit adds no new review thread, or every thread
    it adds is declined by the rule above.
  - CI is **green** when on the current head of PR #30 the Ubuntu job and
    the lint job pass and the macOS job passed in at least one run (the
    pull_request run or the push run) of that head. A macOS job that was
    cancelled with 0 steps (annotation "The job was not acquired by
    Runner of type hosted") has not run: restart it (step 3).
- **Stop conditions:** the plan is finished; the same step failed twice
  for the same cause; or a fault needs a person (a login, a password,
  Copilot cannot be requested by any command in step 1).

## Read first

- `CLAUDE.md`: branch and remote rules (push only to `docgarbanzo`),
  "Working a plan", testing rules.
- `~/.claude/CLAUDE.md`: review gate (code-architect after every change
  until it approves), test gate (test-enforcer), coding rules, no coined
  words.
- `docs/car_yaml.md`: the car yaml format; section "The car loop
  analyzer" describes the graphviz loop graph.
- `donkeycar/assembly/loop_graph/` (`source.py`, `laid.py`,
  `labels.py`, `ends.py`, `uncross.py`, `__init__.py`): the loop graph,
  merged into `car_yaml` from PR #31 on 2026-12-30.
- `.github/workflows/python-package.yml`: CI (Ubuntu with xvfb and
  graphviz plus `libgvplugin-neato-layout8`; macOS with
  `brew install graphviz`).
- Memory files `project_car_yaml_builder.md`, `project_dot_loop_graph.md`,
  `feedback_macos_ci.md` in
  `~/.claude/projects/-Users-dirk-Python-donkeycar/memory/`.

## Context

- **State on 2026-12-30:** `car_yaml` head `6892ccd1` (merge of PR #31,
  loop graph with graphviz) plus this plan file. PR #30 has 71 commits
  that `dev` lacks; `dev` has none that `car_yaml` lacks, so it merges
  without conflict. PR #30 had no review and no review thread yet. Its
  Ubuntu and lint checks passed on `6892ccd1`; its macOS jobs were
  cancelled by GitHub without a runner.
- **Requesting Copilot failed once:** `gh api -X POST
  repos/DocGarbanzo/donkeycar/pulls/30/requested_reviewers -f
  'reviewers[]=copilot-pull-request-reviewer[bot]'` answered with an
  empty `requested_reviewers` list. On PR #31 the user requested the
  Copilot reviews from the GitHub web page; the reviewer login there was
  `copilot-pull-request-reviewer`. `gh` is version 2.90.0.
- **macOS CI (since about November 2026):** GitHub has too few macOS
  arm64 runners. A job no runner takes within 15 minutes is cancelled
  with 0 steps and shows as "fail". On PR #31 the macOS job needed 4 and
  11 restarts before it ran (then it passed). `macos-15-intel` cannot be
  used: TensorFlow 2.19 has no Intel macOS wheels, `uv pip install -e
  ".[pc,dev]"` fails. `macos-15` has the same shortage as
  `macos-latest`. The workflow stays on `macos-latest`.
- **Pi:** `hyper.local`, `~/projects/donkeycar_yaml` is a git worktree of
  `~/projects/donkeycar` and has `car_yaml` checked out; the main
  worktree `~/projects/donkeycar` has `dev` checked out (at `5adfae53`)
  and must not be changed (user rule from 2026-12-19). The car folder
  `~/yamlcar` runs with `PYTHONPATH=~/projects/donkeycar_yaml` through
  `~/yamlcar_run.py`. Never power off the Pi (it needs its button); a
  reboot is allowed.
- **User decisions to respect:** the loop graph look of version 34 is
  accepted (2026-12-29); labels of short arrows moved far sideways and one
  crossing pair of `mapper` arrows in cv_control are known and accepted;
  `ends.clash()` is not symmetric on purpose (prototype behaviour).
- **Open questions of the user, not for this plan:** see "Not in this
  plan".

## Steps

### 1. [ ] Request the Copilot review of PR #30

Goal: a Copilot review of the current head of PR #30 is requested.

- [ ] Update the PR description first (`gh pr edit 30 --repo
  DocGarbanzo/donkeycar --body-file <file>`): the analyzer draws the loop
  graph with graphviz (`dot`, `neato`; not matplotlib and networkx);
  `donkey drive --analyze` needs graphviz installed; the test plan line
  on CI says Ubuntu is green and macOS runs when GitHub has a runner. Keep
  the rest of the body.
- [ ] Try in this order, and stop at the first that works:
  1. `gh pr edit 30 --repo DocGarbanzo/donkeycar --add-reviewer @copilot`
  2. `gh api graphql -f query='mutation($id:ID!){requestReviewsByLogin(input:{pullRequestId:$id,botLogins:["copilot-pull-request-reviewer"]}){pullRequest{id}}}' -f id=$(gh pr view 30 --repo DocGarbanzo/donkeycar --json id --jq .id)`
  3. `gh api -X POST repos/DocGarbanzo/donkeycar/pulls/30/requested_reviewers -f 'reviewers[]=copilot-pull-request-reviewer'`
- [ ] Verify: `gh pr view 30 --repo DocGarbanzo/donkeycar --json
  reviewRequests` lists Copilot, or a Copilot review appears within 15
  minutes (`gh api graphql` on `pullRequest(number:30){reviews}`).
- [ ] If none of the three works: this is a fault that needs a person.
  Ask the user once to click "Reviewers -> Copilot" on
  https://github.com/DocGarbanzo/donkeycar/pull/30, then go on with
  step 2 when the review is there.

Runs in: main agent (short commands).

### 2. [ ] Work through the Copilot findings, round by round

Goal: every Copilot thread of PR #30 is fixed or declined by the decision
rules, replied to and resolved; repeat until Copilot has approved.

- [ ] Wait for the review without a tight loop: poll every 60 s for up to
  60 minutes for a review by `copilot-pull-request-reviewer` submitted
  after the request.
- [ ] Read the open threads:
  `gh api graphql -f query='query{repository(owner:"DocGarbanzo",name:"donkeycar"){pullRequest(number:30){reviewThreads(first:100){nodes{id isResolved comments(first:5){nodes{author{login} path line body}}}}}}}'`
- [ ] For each thread, decide by the decision rules. For a fix: write a
  failing test first, fix the code, run the touched tests and
  `pytest -q donkeycar/tests/test_car_builder.py donkeycar/tests/test_loop_graph.py`
  (venv `~/.venvs/donkeycar`), then the code-architect agent until it
  approves and the test-enforcer agent.
- [ ] Before each push run the full suite in the background
  (`source ~/.venvs/donkeycar/bin/activate && pytest -q
  -p no:cacheprovider donkeycar/tests > <scratch file> 2>&1`, about 6 to
  7 minutes); it must pass (last count on 2026-12-29: 2115 passed, 18
  skipped, before the 4 new loop graph tests and the rewritten keyboard
  tests).
- [ ] Commit (message ends with the attribution lines), push to
  `docgarbanzo car_yaml`.
- [ ] Reply to each thread with the commit or the reason, and resolve it:
  `gh api graphql -f query='mutation($t:ID!,$b:String!){addPullRequestReviewThreadReply(input:{pullRequestReviewThreadId:$t,body:$b}){comment{id}} resolveReviewThread(input:{threadId:$t}){thread{isResolved}}}' -f t=<thread id> -f b='<reply>'`
- [ ] Request the next Copilot review of the new head as in step 1 and
  repeat this step. Done when Copilot has approved (decision rules).
- [ ] Verify: no unresolved thread on PR #30; the last Copilot review is
  of the current head and added no thread that was fixed.

Runs in: main agent for decisions and commits; a subagent may read a large
diff of a finding's file when the main context gets long.

### 3. [ ] Get CI green on the head of PR #30

Goal: CI green by the decision rules on the final head.

- [ ] Find the runs of the head:
  `gh run list --repo DocGarbanzo/donkeycar --branch car_yaml --workflow "Python package and test" --limit 4 --json databaseId,headSha,event,status,conclusion`
- [ ] A failed Ubuntu or lint job, or a macOS job that ran steps and
  failed, is a real failure: read its log (`gh api
  repos/DocGarbanzo/donkeycar/actions/jobs/<job id>/logs`), fix test
  first as in step 2, push, and start this step again.
- [ ] A macOS job cancelled with 0 steps: restart it until a runner takes
  it, in the background, with a script like this (zsh):

  ```zsh
  repo=DocGarbanzo/donkeycar; id=<run id>
  for attempt in $(seq 1 16); do
    gh run watch $id --repo $repo > /dev/null 2>&1
    mac=$(gh run view $id --repo $repo --json jobs --jq '.jobs[]|select(.name|test("macos"))|"\(.conclusion) \(.steps|length)"')
    echo "$(date +%H:%M) attempt $attempt: macOS $mac"
    [[ $mac == "cancelled 0" ]] || break
    gh run rerun $id --repo $repo --failed > /dev/null 2>&1; sleep 20
  done
  ```

  16 attempts of 15 minutes each are 4 hours. If all 16 are cancelled,
  start it once more (a second failure of the same cause stops the plan).
- [ ] Verify: `gh pr checks 30 --repo DocGarbanzo/donkeycar` shows the
  Ubuntu and lint jobs passed and a passed macOS job for the head, and
  `gh pr view 30 --repo DocGarbanzo/donkeycar --json mergeStateStatus`
  is `CLEAN` (a cancelled macOS job of the other run of the same head
  may leave it `UNSTABLE`; restart that one too).

Runs in: main agent; the restart loop runs as a background command.

### 4. [ ] Check the car on the Pi

Goal: the final head of `car_yaml` still builds and runs the donkey5 car.

- [ ] `ssh hyper.local 'cd ~/projects/donkeycar_yaml && git fetch -q
  docgarbanzo && git merge -q --ff-only docgarbanzo/car_yaml && git log
  --oneline -1'`.
- [ ] Run the car for 25 s without moving it and stop it with SIGINT:
  `ssh hyper.local 'cd ~/yamlcar && (~/env/bin/python ~/yamlcar_run.py
  drive --template car.yaml > /tmp/pr30_drive.log 2>&1 &); sleep 25;
  pkill -INT -f "template car.yaml"; sleep 8; grep -E
  "Traceback|Built car|Ran [0-9]+ vehicle" /tmp/pr30_drive.log'`.
- [ ] Verify: "Built car from car.yaml with 18 parts", "Ran ... vehicle
  loops", no Traceback, no process left (`pgrep -af "template car.yaml"`).
  Two "Failed to load json" errors of the Pico at shutdown are known from
  2026-12-22 and not a failure.
- [ ] If `hyper.local` does not answer: a fault that needs a person; ask
  the user to switch the Pi on.

Runs in: main agent.

### 5. [ ] Merge PR #30 into dev

Goal: PR #30 merged by a merge commit, as PR #31 was.

- [ ] Only when steps 2-4 are checked off: `gh pr merge 30 --repo
  DocGarbanzo/donkeycar --merge`.
- [ ] Verify: `gh pr view 30 --repo DocGarbanzo/donkeycar --json
  state,mergedAt` gives `MERGED`; `git fetch docgarbanzo && git rev-list
  --count docgarbanzo/dev..docgarbanzo/car_yaml` gives 0.

Runs in: main agent.

### 6. [ ] Delete car_yaml everywhere and continue on dev

Goal: `car_yaml` exists nowhere; the Mac and the Pi worktree are on
`dev`; this plan is closed.

- [ ] Mac: `git switch dev && git merge --ff-only docgarbanzo/dev && git
  branch -d car_yaml`; `git push docgarbanzo --delete car_yaml`.
- [ ] Pi: in `~/projects/donkeycar_yaml` run `git fetch -q docgarbanzo &&
  git checkout -q --detach docgarbanzo/dev && git branch -D car_yaml`
  (`dev` is checked out in the main worktree `~/projects/donkeycar`,
  which stays untouched). `~/yamlcar_run.py` keeps working, as it uses
  this worktree.
- [ ] Close the plan: move its lasting findings (how Copilot is
  requested, how the review ended, the macOS restarts needed) into
  `docs/car_yaml.md` only if they belong there (the macOS runner facts
  belong in the memory file `feedback_macos_ci.md`, not in the docs);
  delete this file; in `CLAUDE.md` set "Working a plan" back to "There
  is no open plan now"; the "Deploy to Raspberry Pi" text of
  `CLAUDE.md` names `new_dev`: leave it unless the user asks.
  Commit on `dev` (the push to `docgarbanzo dev` is allowed) and push.
- [ ] Update the memory file `project_car_yaml_builder.md` (PR #30
  merged on the date, `car_yaml` deleted, the Pi worktree on `dev`) and
  `project_dot_loop_graph.md`.
- [ ] Verify: `git branch -a | grep car_yaml` is empty on the Mac;
  `ssh hyper.local 'cd ~/projects/donkeycar_yaml && git branch | grep
  car_yaml'` is empty; `ls docs/pr30_merge_plan.md` fails.

Runs in: main agent.

## Not in this plan

These are questions the user has not decided; the plan does not change
them:

- **Size of the loop graph code** (about 900 lines in
  `donkeycar/assembly/loop_graph/`): keep it, plain dot only, or plain dot
  plus label placement.
- **macOS CI:** keep restarting, drop the macOS job from the required
  checks, or add an Intel macOS job without TensorFlow.
- **Old action versions** in the workflow: `actions/checkout@v4` (v7.0.1
  is out) and `astral-sh/setup-uv@v5` (v10.4.2 is out): a separate PR.
- **graphviz on the Pi:** not installed; `--analyze` there stops with a
  Python error trace that names graphviz.
- **Pico "Failed to load json" at shutdown:** known since 2026-12-22.
- **`main` is 2176 commits behind `dev`;** the default branch of the fork
  is `dev`. New work continues on `dev`.
