# Contributing

Bug reports, measurements from real phones, documentation and code are all welcome. For anything
large, open an issue first so we can agree on the approach.

## Report a problem

Please include the phone model, Android version, app version, the text at the top of the screen, and
what you expected. Compare sizes with a tape or laser if you can. **Do not post raw scans, photos of
homes or people, or exact home locations.**

## Make a change

1. Fork the repository and create a branch.
2. Make the change. Put logic into the engine rather than `app.cpp` or Java, so it can be tested.
3. Add or extend a simulation in `tests/` that fails without your change.
4. Run `tests/run.sh` and, for memory-related changes, `SANITIZE=1 tests/run.sh`.
5. **Update `README.md` in the same pull request**, and `docs/USER_GUIDE.md` if users will notice.
   `tests/check_readme.py` finds missing files, broken links and an outdated version number.
6. Open a pull request. Say what you tested in simulation and what on a real phone.

## House rules

- **Be honest about accuracy.** Show estimated values differently from measured ones, and give an error
  with every position.
- **Do not loosen a test to make it pass** unless the test itself is wrong. Explain why if so.
- **Keep it on the phone.** No uploads, tracking or accounts.
- **Keep people out.** Photos must not be stored before people and vehicles have been looked for.
- C++17, standard library only in the engine, two-space indent, lines up to about 110 characters.
- Comments explain why, in plain English. New source files start with
  `// SPDX-License-Identifier: Apache-2.0`.
- Saved places must stay readable: add new data at the end of the file format and keep reading old files.
- New dependencies need a licence compatible with Apache 2.0 and an entry in `NOTICE`.

## Publish a release (maintainers)

1. Raise `versionName` in `app/build.gradle` and the version in `README.md`.
2. Write `docs/releases/vX.Y.md`. Say what was tested only in simulation.
3. Merge to `main`, then run `git tag vX.Y && git push origin vX.Y`, or choose *Releases > Draft a new
   release* on GitHub, create the tag `vX.Y` there and publish it.

GitHub tests and builds the tag, then adds the APK and the notes a few minutes later.

## Licence of contributions

By submitting a contribution you agree that it is licensed under the Apache License 2.0, as described in
section 5 of the [licence](LICENSE). Only submit work you have the right to share.
