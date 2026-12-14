# Reporting a defect

Report a defect that could affect security privately, through GitHub: on this repository's **Security** tab, choose **Report a vulnerability**. Please do not open a public issue or pull request for it.

Say which release or commit you found it in, what the defect lets a peer or a program do, and how to see it: a program or the steps that show it, if you have them.

## In scope

lightio's own code: `src/`, `include/` and the build. A defect is in scope when lightio does not keep a contract its headers state, or one of the rules of its design, and in particular when:

- a remote peer, or input a program passes to lightio, can corrupt memory, read memory it should not, or make lightio exceed a cap, keep a slot, an fd or memory past its limit, or wait without a bound;
- a misuse of the API that lightio documents as stopping the program goes on instead;
- lightio's use of io_uring exposes more than the operations it documents.

Out of scope here:

- defects in lightc, which lightio is built on: report them to lightc;
- defects in the kernel's io_uring itself: report them to the kernel's security team. Tell us too if lightio should stop using what they touch;
- programs built on lightio, which their authors look after.

## Which releases get fixes

Until 1.0.0, only the latest release gets fixes, as a new patch release. A fix that needs a newer kernel than the release's floor waits for a minor release.

## After a report

A defect stays out of the repository's public files until its fix is released. The release's changelog then says what was wrong, not how to make use of it.
