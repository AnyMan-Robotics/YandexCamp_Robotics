# Unity MCP project instructions

This is a Unity project. For every task that reads or changes Unity Editor state, scenes, GameObjects, components, assets, scripts, packages, UI, graphics, animation, physics, tests, profiling, builds, or generated assets, use the `unity-mcp-orchestrator` skill and the connected Unity MCP server.

## Discovery and instance selection

Unity MCP is dynamic; do not assume a remembered tool list is current.

1. Read `mcpforunity://instances`.
2. If more than one Editor is connected, call `set_active_instance` with the exact `Name@hash` before any project-specific request.
3. Read `mcpforunity://custom-tools` to discover project-provided tools.
4. Read `mcpforunity://tool-groups` to discover available and enabled tool groups. Enable a required optional group with `manage_tools(action="activate", group="<group>")`.
5. Read `mcpforunity://project/info` when package, render-pipeline, UI, input-system, or Unity-version details matter.

The server may appear as `unityMCP` or `local_mcp`; these are aliases for the same Unity MCP toolset.

## Resource-first workflow

Always inspect relevant resources before mutating Unity state:

1. Read `mcpforunity://editor/state` and continue only when `data.advice.ready_for_tools` is true and compilation/domain reload is not blocking tools.
2. Inspect the target scene/object/asset with resources and discovery tools such as `find_gameobjects`.
3. Perform the smallest necessary mutation.
4. Verify through resources, `read_console`, tests, and/or `manage_camera(action="screenshot", include_image=true)`.

Resource names are not resource URIs. Use the exact URI returned by MCP resource listing. Resource payloads are wrapped under a top-level `data` field.

## Core operating rules

- Use `batch_execute` for multiple independent or repetitive operations. Use `fail_fast=true` when later operations depend on earlier ones.
- Use pagination and follow `next_cursor`. Start hierarchy/object queries with modest page sizes.
- Find GameObjects first, then prefer instance IDs over ambiguous names.
- Instantiate prefabs with `manage_gameobject(action="create", prefab_path="...")`; use `manage_prefabs` for prefab asset authoring/editing.
- Before executing a menu command, inspect `mcpforunity://menu-items`.
- Prefer `unity_reflect` over memory when verifying Unity APIs. Use `unity_docs` for official usage details after reflection. Trust live reflection, then project assets, then documentation.
- For shader/material work, search the project's actual shaders with `manage_asset` before selecting shader names.
- Treat examples and property payloads as templates. Validate component/property shapes against the live project.
- Use screenshots to verify visual work. Prefer `include_image=true`; use `batch="surround"` or Scene View capture when one angle is insufficient.
- After major mutations, read Unity Console errors and warnings.

## Script editing workflow

1. Inspect the existing script and obtain its SHA with `get_sha` when editing.
2. Prefer `script_apply_edits` for structured or anchor-based changes. Use `apply_text_edits` only when exact verified line/column edits are appropriate.
3. `create_script` and `script_apply_edits` already import the asset and request compilation; do not call `refresh_unity` redundantly.
4. Poll `mcpforunity://editor/state` until compilation and domain reload finish.
5. Call `read_console` for compilation errors before attaching or using newly compiled types.
6. Run relevant EditMode/PlayMode tests when available and poll asynchronous jobs with `get_test_job`.

## Available tool groups

- `core`: scene, GameObject, component, asset, material, camera, graphics, physics, package, prefab, editor, build, console, and script tools.
- `animation`: `manage_animation`.
- `asset_gen`: `generate_audio`, `generate_image`, `generate_model`, `import_model`, `import_model_file`.
- `docs`: `unity_docs`, `unity_reflect`.
- `probuilder`: `manage_probuilder`.
- `profiling`: `manage_profiler`.
- `scripting_ext`: `execute_code`, `manage_scriptable_object`.
- `testing`: `run_tests`, `get_test_job`.
- `ui`: `manage_ui`.
- `vfx`: `manage_shader`, `manage_texture`, `manage_vfx`.

## Important resources

- Editor: `mcpforunity://editor/state`, `mcpforunity://editor/selection`, `mcpforunity://editor/windows`, `mcpforunity://editor/prefab-stage`.
- Project: `mcpforunity://project/info`, `mcpforunity://project/tags`, `mcpforunity://project/layers`.
- Scene/rendering: `mcpforunity://scene/cameras`, `mcpforunity://scene/volumes`, `mcpforunity://rendering/stats`, `mcpforunity://pipeline/renderer-features`.
- Dynamic capabilities: `mcpforunity://instances`, `mcpforunity://custom-tools`, `mcpforunity://tool-groups`.
- Parameterized inspection: `mcpforunity://scene/gameobject/{instance_id}`, its component resources, prefab resources, and `mcpforunity://tests/{mode}`.

Never report a Unity change as complete until the live Editor state has been checked and the result has been verified proportionally to its risk.
