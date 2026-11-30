"""PSI toolbar tab - shared by every add-in of the suite.

Each add-in ships an IDENTICAL copy of this file (fusion-psi-suite/psi_tab.py is the
master; tools/patch_psi_tab.py copies it). All add-ins run in one interpreter, so the
first copy imported serves everyone; keeping them identical makes that harmless.

place(ui, cmd_def, group) puts a button in the PSI tab of the Design workspace, in the
panel of its function, creating tab and panel on first use and keeping the panel
order below whatever order the add-ins happen to start in. unplace(ui, cmd_id)
removes it and deletes the panel / tab once empty.
"""

WORKSPACE = 'FusionSolidEnvironment'
TAB_ID = 'PSISuiteTab'
LEGACY_TAB_IDS = ['PSDSuiteTab']
TAB_NAME = 'PSI'

# group key -> (panel id, panel name), in display order
PANELS = [
    ('mesh', 'PSISuite_Mesh', 'Mesh'),
    ('fit', 'PSISuite_Fit', 'Fit'),
    ('surface', 'PSISuite_Surface', 'Surface'),
    ('implant', 'PSISuite_Implant', 'Implant'),
    ('output', 'PSISuite_Output', 'Output'),
]


def _tab(ui, create):
    ws = ui.workspaces.itemById(WORKSPACE)
    if ws is None:
        return None
    if create:
        for old in LEGACY_TAB_IDS:
            t = ws.toolbarTabs.itemById(old)
            if t is not None:
                for k in range(t.toolbarPanels.count - 1, -1, -1):
                    t.toolbarPanels.item(k).deleteMe()
                t.deleteMe()
    tab = ws.toolbarTabs.itemById(TAB_ID)
    if tab is None and create:
        tab = ws.toolbarTabs.add(TAB_ID, TAB_NAME)
    return tab


def _panel(tab, group):
    keys = [g for g, _i, _n in PANELS]
    k = keys.index(group) if group in keys else len(keys) - 1
    _g, pid, name = PANELS[k]
    panel = tab.toolbarPanels.itemById(pid)
    if panel is not None:
        return panel
    after = None
    for _g2, pid2, _n2 in PANELS[k + 1:]:
        if tab.toolbarPanels.itemById(pid2) is not None:
            after = pid2
            break
    if after:
        return tab.toolbarPanels.add(pid, name, after, True)
    return tab.toolbarPanels.add(pid, name)


def place(ui, cmd_def, group, promoted=True):
    tab = _tab(ui, True)
    if tab is None:
        return None
    panel = _panel(tab, group)
    ctrl = panel.controls.itemById(cmd_def.id)
    if ctrl is None:
        ctrl = panel.controls.addCommand(cmd_def)
    ctrl.isPromoted = promoted
    ctrl.isPromotedByDefault = promoted
    return ctrl


def adopt(ui, entries):
    """entries: [(cmd_id, group)]. Moves each existing command's button out of
    Fusion's own panels into the PSI tab. Returns the ids placed."""
    own = set(pid for _g, pid, _n in PANELS)
    done = []
    for cmd_id, group in entries:
        cd = ui.commandDefinitions.itemById(cmd_id)
        if cd is None:
            continue
        for i in range(ui.allToolbarPanels.count):
            panel = ui.allToolbarPanels.item(i)
            if panel.id in own:
                continue
            c = panel.controls.itemById(cmd_id)
            if c is not None:
                c.deleteMe()
        place(ui, cd, group)
        done.append(cmd_id)
    return done


def unplace(ui, cmd_id):
    tab = _tab(ui, False)
    if tab is None:
        return
    for _g, pid, _n in PANELS:
        panel = tab.toolbarPanels.itemById(pid)
        if panel is None:
            continue
        ctrl = panel.controls.itemById(cmd_id)
        if ctrl is not None:
            ctrl.deleteMe()
        if panel.controls.count == 0:
            panel.deleteMe()
    if tab.toolbarPanels.count == 0:
        tab.deleteMe()
