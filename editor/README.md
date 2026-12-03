Stage 5 editor core (library `nexus_editor`): headless, no UIKit/Metal dependency, unit tested on Linux.
Editor.h = facade (selection, undo/redo, scene IO, viewport input), Gizmo.*, EditorCamera.h, Project.*, EditorViewport.cpp (picking, gestures, overlay),
EditorPanels.cpp (panels + actions as JSON), EditorPhysics.cpp (Stage 6: play / pause / step / stop, physics authoring commands, `physics` panel; collider gizmos live in EditorViewport.cpp). The runtime must not link this library. See docs/EDITOR.md.
