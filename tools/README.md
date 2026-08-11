# tools/

Small operator helpers that are not ROS packages.

## `rrun` — REAL-1 ROS environment wrapper

Deployed to REAL-1 at `~/bin/rrun`. Sources the built colcon workspace, sets
`RMW_IMPLEMENTATION` / `ROS_DOMAIN_ID`, and `cd`s to the correct one of REAL-1's
two workspaces before exec'ing the command.

Deploy / redeploy:

```bash
scp tools/rrun kinova@10.12.140.145:/tmp/rrun.new
ssh kinova@10.12.140.145 'mkdir -p ~/bin && mv /tmp/rrun.new ~/bin/rrun && chmod +x ~/bin/rrun && ~/bin/rrun --env'
```

Verify after deploying — `~/bin/rrun --env` prints the resolved environment and
runs nothing.

Call it by absolute path from SSH: `ssh host '~/bin/rrun ...'`. A non-login
shell does not put `~/bin` on `PATH`.

See the "Use `~/bin/rrun` for remote commands" section of `CLAUDE.md` for the
canonical REAL-1 paths and which workspace holds which script.
