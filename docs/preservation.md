# Preserving MotionScribe

[Project](../README.md) · [Engineering evidence](verification.md) · [Course archive](../coursework/README.md)

Keep the organization repository as the source of truth. As checked on 2026-12-14, it was public, with no public forks or published GitHub Releases. The annotated [v1.0.0 tag](https://github.com/upenn-embedded/ESE5190-MotionScribe/tree/v1.0.0) points to `385826f2fcee1d259f80cafa763a59f4855b190a`. The [Pages site](https://upenn-embedded.github.io/ESE5190-MotionScribe/) was reachable and its last successful deployment matched the then-current main commit `cdc577f`. Organization access can change.

## After a reviewed release

1. Confirm a complete, non-shallow checkout with all remote branches. Fetch branches and tags. Compare the advertised heads with the corresponding remote-tracking refs. Keep the tag fixed.
2. Save a [Git bundle](https://git-scm.com/docs/git-bundle) outside the repository under a new filename. The example includes local branches, origin branches and tags with their reachable history. It excludes private tool checkpoints, reflogs and unstaged files. Copy the verified bundle and SHA-256 to separate storage under team-approved access controls.
3. Check the public website and video signed out. Preserve the authorized original video separately with its checksum and owner. Confirm that a second maintainer has access to the course records, media and deployment configuration.

```sh
git rev-parse --is-shallow-repository
git fetch origin --tags
git ls-remote --heads --tags origin
git for-each-ref --format="%(objectname) %(refname)" refs/remotes/origin refs/tags
git bundle create ../motionscribe-YYYY-MM-DD.bundle --branches --tags --remotes=origin
git bundle verify ../motionscribe-YYYY-MM-DD.bundle
git bundle list-heads ../motionscribe-YYYY-MM-DD.bundle
```

Use `Get-FileHash` in PowerShell or `sha256sum` on Linux. During an actual recovery, clone the verified bundle with `-b main` and inspect its listed refs. A remote-only branch recorded as `refs/remotes/origin/NAME` can be recovered with `git fetch <bundle-path> refs/remotes/origin/NAME:refs/heads/NAME` if that local branch does not already exist. Verify the tag commit and run the [host suite](engineering.md#host-tests).

A bundle contains Git history. [GitHub metadata and other assets](https://docs.github.com/en/repositories/archiving-a-github-repository/backing-up-a-repository) such as PR discussions, issue history, release attachments, CI artifacts and Pages settings need separate retention. No submodule or LFS dependency was identified for the current tree. Check again if large assets move. The merged Pages feature branches and integration snapshot are archival candidates for team review. Preserve the contributor branches, especially the unmerged Cartesian calibration commit on `fangdong`. A personal fork would help only if independent public continuity becomes necessary and the team agrees. Keep development upstream.

## Website, media and permissions

- The static site lives in [docs](./) with a `.nojekyll` marker. Preview with `python3 -m http.server 8000 --bind 127.0.0.1 --directory docs`. Check the demo, reports, images and [command replay](assets/mit-v1.csv). Production links target main. Before moving hosting, review canonical and social URLs, source links and the video embed. Pages publishes the /docs directory on main. For a release, check the deployment commit and the public site. The [social card](assets/motionscribe-social.jpg) is the website Open Graph image. If it changes, update the separate GitHub Social preview upload too.
- [Final video](https://drive.google.com/file/d/1pr331Fegfl4WxxYpgO53VG3bhnjaFLOQ/view) uses Google Drive for both the embed and direct link. Its landing page returned the video title. Playback and future access are independent of Git. The older MP4 and MOV files under coursework are development evidence. The [prototype image](../hardware/evidence/touch-to-ink.webp) and [final report](documents/MotionScribe_Final_Demo.pdf) stay in Git. The fitted holder's editable CAD and printable mesh are missing.
- No repository-wide license was found. Keep the original notices and consult the team and course staff before licensing or redistributing materials. The capture project includes [CMSIS](../software/path-processing/Drivers/CMSIS/LICENSE.txt), [ST device](../software/path-processing/Drivers/CMSIS/Device/ST/STM32F4xx/LICENSE.txt) and [ST HAL](../software/path-processing/Drivers/STM32F4xx_HAL_Driver/LICENSE.txt) terms. The ST files point first to package terms and specify separate fallback terms. The firmware also needs the [pinned CMSIS archives](../software/motion-control/CMakeLists.txt), ST device pack and Arm toolchain. Record versions and retain permitted installers with their notices for offline recovery.
