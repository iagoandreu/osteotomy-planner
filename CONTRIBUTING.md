# Contributing to Osteotomy Planner

Thanks for wanting to help. Osteotomy Planner is an Autodesk Fusion add-in. This page says how to run it from a clone, how to check a change, and what help is most welcome.

This tool is part of the [PSI suite](https://github.com/iagoandreu/fusion-psi-suite); its [CONTRIBUTING](https://github.com/iagoandreu/fusion-psi-suite/blob/main/CONTRIBUTING.md) has the rules every tool follows.

## Running it locally

You need Autodesk Fusion (Windows or macOS). Nothing else: the add-in only uses the Python that ships with Fusion.

1. Clone the repository.
2. Install it into Fusion:
   - Windows: `powershell -ExecutionPolicy Bypass -File install.ps1` copies it to `%APPDATA%\Autodesk\Autodesk Fusion 360\API\AddIns\OsteotomyPlanner`.
   - Any platform: in Fusion open **Utilities > Add-Ins > Scripts and Add-Ins**, then on the *Add-Ins* tab click **+** and pick the cloned folder.
3. Run **OsteotomyPlanner** from that dialog. Tick *Run on Startup* to keep it loaded.

### Where the code is

| File | What it does |
|---|---|
| `OsteotomyPlanner.py` | Command registration and lifecycle only. Fusion keeps it loaded: after changing it, stop and run the add-in again. |
| `osp_core.py` | The working code. It is re-imported on each command, so the next click runs your edit without restarting the add-in. |
| `osp_link.py` | Helpers used by the core. |
| `psi_tab.py` | The shared PSI toolbar tab, copied unchanged from the suite. Do not edit it here. |
| `install.ps1` | Copies the add-in into Fusion. Add any new file the add-in needs to its list. |

## Checking a change

The offline tests run without Fusion:

```
py -3.10 tests/test_link.py
```

(`py -3.10` is the Windows launcher; elsewhere use `python3`.) They must all pass before a pull request.

Always test in a new document, never in a design that holds real work.

## Reporting a problem

Open an issue with your Fusion version and OS, what you selected, the settings you used and what you expected. A screenshot helps.

**Never attach patient data**: no patient mesh, CT export, case number or name, not in an issue and not in a screenshot. Reproduce the problem on a primitive (box, cylinder, sphere) or a public model.

## Help that is welcome

- Bug reports with a small reproduction, especially from a Fusion version or a macOS setup the author does not use.
- Places where the Fusion API does not behave as documented: say what you called and what came back.
- Clearer wording in the README, written for someone who has not read the code.

## Pull requests

The default branch is protected: every change, including the author's, goes through a pull request. Fork, branch, keep the change focused, run the tests, and say in the pull request what you changed and how you checked it. For a geometry change, say how far the result is from its input (rms / worst deviation) where that applies.

By contributing you agree that your work is released under the [MIT License](LICENSE).
