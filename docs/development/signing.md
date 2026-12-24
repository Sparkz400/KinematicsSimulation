# Releasing and signing

How a release is made, what guards it, and what the owner has to do so that Windows and macOS trust the programs.
Everything here is built into the workflows; without the secrets below a run says that the files are unsigned and goes on.

## A release

1. On main: version in `Cargo.toml` and `CITATION.cff`, a section for it in `CHANGELOG.md`, merged, `ci-ok` green.
2. Actions, **Release**, "Run workflow" on main: the dry run. It builds, signs and tries every package on clean systems
   (`packages.yml`) and stops before the draft. Its files are kept for seven days in the run, attested by nothing.
3. Tag that same commit `v<version>` and push the tag. `release.yml` and `publish-python.yml` start with
   `tools/release_gate.sh`: tag, `Cargo.toml` and `CITATION.cff` agree, the commit is on main, and on this very commit a run
   of `ci.yml` on main passed, by push or by hand (the Monday run of `deny` does not count), and so did a dry run on main
   (one on a side branch or a tag does not count). Then everything is built once more, attested with the tag's name, and drafted.
   Where GitHub had no macOS runner, the run is red and drafts nothing, though Windows and Linux were tried: `rerun.yml` starts the
   missing jobs again every hour. A release always has a real macOS run behind it.
4. Read the draft and publish it. `release-verify.yml` then checks every file's attestation against the tag; a file that
   was not built by that tag's run turns the release into a draft again.

What happened with 1.2.0: the tag's run failed (a package without a hash in the list for fmpy), so the files came from a
run by hand on a side branch. Now the lists with hashes are checked on every pull request (job `catalogue`), a run by hand
cannot attest a release's files, and a tag whose dry run did not pass builds nothing.

### Settings on GitHub (once, by the owner)

The workflows run without these; each closes a way around them.

- **Labels** `macos`, `windows` and `installers` (Issues, Labels): a pull request with one runs more (see CONTRIBUTING.md).
- **Environment `release`** (Settings, Environments): deployment branches and tags "Selected", one rule: tag `v*`. The
  draft is made in it.
- **Environment `signing`**: "Selected", the rules branch `main` and tag `v*`. The secrets below go in here, not into the
  repository's: then no pull request and no side branch can read them.
- **Environment `pypi`** (exists): the rule tag `v*`.
- **Tag ruleset** (Settings, Rules, Rulesets, New tag ruleset): target `v*`, restrict updates and deletions, so that a
  tag cannot move once released.
- **Immutable releases** (Settings, General, Releases): files of a published release cannot be exchanged any more. The
  draft has all its files before it is published, so nothing else changes.

## What is signed how

| Files | Signature | Needs |
| --- | --- | --- |
| Every file of a release and the wheels | Sigstore, by GitHub's build attestation, bound to the workflow, the tag and the commit | nothing; done |
| `sim-app.exe`, `sim-cli.exe`, `sim-opcua.exe`, `sim_fmi.dll`, the MSI | Authenticode with a timestamp | SignPath, or a certificate |
| The macOS programs and library | Developer ID with the hardened runtime and a timestamp, notarised | Apple Developer Program |
| .deb, Linux tarball | Sigstore only: apt checks signatures of repositories, not of single files | done |

### Where the secrets are

`packages.yml` compiles in the job `build`, which has no secret: a build script of any dependency runs there. The job
`package` starts on a fresh runner from the compiled programs, runs no cargo, and is the only one in the environment
`signing`. Its order: sign the programs, install WiX, pack zip and MSI, sign the MSI, so the MSI holds signed programs
and is signed itself. A secret is set only in the step that uses it: `package.ps1 sign` and `sign-msi` (signtool),
`package.sh sign` (codesign, notarytool), the action of SignPath. WiX is installed and run in steps without one.

Checking a download: [docs/install.md](../install.md).

### Windows: which service

| | Cost | Who can have it | Key | Verdict |
| --- | --- | --- | --- | --- |
| [SignPath Foundation](https://signpath.org) | free for open source | projects with an OSI licence, a public repository, a release and builds on CI; each release is approved by hand | theirs; the certificate names SignPath Foundation | **taken**: free and open to a single person in Germany |
| [Azure Artifact Signing](https://learn.microsoft.com/en-us/azure/artifact-signing/quickstart) (was Trusted Signing) | monthly fee, paid Azure subscription | for public trust: organisations in the EU and other regions, single developers in the USA and Canada only (read 23 December 2026) | Microsoft's | only with a registered company |
| Certificate from a CA with `signtool` | some hundred euros a year | anyone with an identity check | since June 2023 on a token or in the CA's cloud; no exportable PFX for a public one | the PFX way works here, for a company's own CA and for tests |

A signature alone does not silence SmartScreen at once: its reputation grows with the downloads.

### Steps: SignPath

1. Turn on two-factor sign-in for the GitHub account.
2. Apply at <https://signpath.org/apply> with the repository. The [terms](https://signpath.org/terms) ask for a section "Code
   signing policy" on the project's page once accepted. Put this into README.md, below "Getting started", and into
   `docs/install.md`:

   > **Code signing policy.** Free code signing provided by [SignPath.io](https://signpath.io), certificate by
   > [SignPath Foundation](https://signpath.org). Committer, reviewer and approver: the owner of this repository. The
   > programs transfer no information to other systems unless the user asks for it.

3. In SignPath: a project with this repository's URL, the predefined trusted build system GitHub.com linked to it and
   its GitHub app installed for this repository only, the signing policies `test-signing` and `release-signing` (the
   latter with yourself as approver), and as its artifact configuration:

   ```xml
   <?xml version="1.0" encoding="utf-8"?>
   <artifact-configuration xmlns="http://signpath.io/artifact-configuration/v1">
     <zip-file>
       <zip-file path="kinematics-simulation-*-windows-x64.zip">
         <pe-file-set product-name="Kinematics Simulation">
           <include path="*/bin/*.exe" min-matches="3" max-matches="3"/>
           <include path="*/bin/sim_fmi.dll"/>
           <for-each><authenticode-sign/></for-each>
         </pe-file-set>
       </zip-file>
       <msi-file path="kinematics-simulation-*-windows-x64.msi">
         <pe-file-set product-name="Kinematics Simulation">
           <include path="**/*.exe" min-matches="3" max-matches="3"/>
           <include path="**/sim_fmi.dll"/>
           <for-each><authenticode-sign/></for-each>
         </pe-file-set>
         <authenticode-sign/>
       </msi-file>
     </zip-file>
   </artifact-configuration>
   ```

   Written after SignPath's documentation; only SignPath itself can check it, which it does when it is saved.
4. In a user of SignPath for CI: an API token with the right to submit. In GitHub's environment `signing`: the secret
   `SIGNPATH_API_TOKEN` and the variables `SIGNPATH_ORGANIZATION_ID` and `SIGNPATH_PROJECT_SLUG`.
5. Run the dry run: it takes `test-signing`, whose certificate nobody trusts. On the tag's run approve the request in
   SignPath within an hour; if it took longer, "Re-run failed jobs".

### Steps: a certificate as PFX

In the environment `signing`: `WINDOWS_CERTIFICATE` (`base64 -w0 cert.pfx`) and `WINDOWS_CERTIFICATE_PASSWORD`.
`signtool` signs (SHA-256, timestamp from DigiCert). Leave `SIGNPATH_API_TOKEN` out then.

### Steps: macOS

1. Join the [Apple Developer Program](https://developer.apple.com/programs/) (99 USD a year).
2. At developer.apple.com, Certificates: a **Developer ID Application** certificate (the signing request comes from
   Keychain Access, or without a Mac from `openssl req -new -newkey rsa:2048 -nodes -keyout key.pem -out request.csr`). Join
   it with its key: `openssl pkcs12 -export -legacy -inkey key.pem -in cert.pem -out cert.p12`.
3. In App Store Connect, Users and Access, Integrations: a team key with the role Developer; its `.p8` file can be
   loaded once only.
4. In the environment `signing`: `MACOS_CERTIFICATE` (`base64` of `cert.p12`), `MACOS_CERTIFICATE_PASSWORD`,
   `MACOS_NOTARY_KEY` (the text of the `.p8` file), `MACOS_NOTARY_KEY_ID`, `MACOS_NOTARY_ISSUER`.

`tools/sign_macos.sh` signs the universal programs before they are packed and has them notarised. A ticket cannot be stapled to a bare program,
so Gatekeeper asks Apple at the first start. While there is no certificate, `packages.yml` rehearses the signing on
the runner with one it makes itself.

After the first signed release: change the sentences on signing in README.md and `docs/install.md`.

## Without a workflow

`pwsh tools/package.ps1` (Windows; WiX 5 for the MSI) and `sh tools/package.sh` (Linux, macOS) build the same files
locally into `dist/`, signed where the variables above are set. The tests of the installers change the system they run on, so `tools/test_msi.ps1` runs on a
GitHub runner only, and `tools/test_package.sh deb` in a container.
