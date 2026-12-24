# Canvas2D UI

Canvas2D is the Engine's screen-space UI layer. It provides panels, buttons, images,
UTF-8 text, nested containers, layout and input routing. It is renderer-backed and
uses the shared Renderer3D overlay pipeline; game projects should not create their
own UI renderer.

## Lifecycle

Canvas2D owns its quad mesh and text textures. Image textures passed to addImage remain
owned by the caller. Destroy the Canvas before destroying its Renderer3D so owned GPU
resources can be released:

~~~cpp
yw::ui::Canvas2D canvas;
if (!canvas.create(renderer)) {
    // Handle renderer/UI initialization failure.
}

// Add widgets and render each frame...

canvas.destroy(renderer);
~~~

Text uses SDL_ttf with HarfBuzz shaping, including right-to-left script layout. Supply a font file from the consuming game;
WorldEngine does not impose a particular font or bundle a game-specific typeface.
The font file must be included in the game's runtime assets and readable through SDL I/O.

## Widgets and layout

- addPanel: non-interactive visual panel.
- addButton: interactive button with normal, hover and pressed styles.
- addImage: displays a caller-owned UI TextureHandle.
- addText: rasterizes shaped UTF-8 text into a Canvas-owned GPU texture. The supplied bounds are the layout box; its width is the wrapping limit, while glyphs render at their natural font size.
- addContainer: creates a parent for child widgets.

Container children are positioned relative to their parent. Absolute layout uses each
child's local x/y. Horizontal and Vertical layouts place children in insertion order,
using each child's width/height, container padding and spacing. fillCrossAxis fills the
cross-axis extent inside the padding.

~~~cpp
using namespace yw::ui;

const CanvasWidgetId panel = canvas.addContainer(
    {24, 24, 360, 220}, {18, 24, 34, 230},
    {CanvasLayoutDirection::Vertical, 12.0f, 8.0f, true});

const CanvasWidgetId start = canvas.addButton(
    {0, 0, 180, 42}, buttonStyle, [] { /* start game */ });
canvas.setParent(start, panel);

const CanvasWidgetId title = canvas.addText(
    renderer, {0, 0, 300, 32}, "Assets/Fonts/Interface.ttf",
    "WorldEngine", 24.0f, {245, 248, 255, 255});

// Explicit right-to-left direction for Persian/Arabic labels:
const CanvasWidgetId persianTitle = canvas.addText(
    renderer, {0, 40, 300, 32}, "Assets/Fonts/Persian.ttf",
    "سلام", 24.0f, {245, 248, 255, 255}, CanvasTextDirection::RightToLeft);
canvas.setParent(title, panel);
~~~

setText replaces a text widget's texture and releases its previous texture. Removing a
container removes its descendants. Removing or clearing Canvas-owned text widgets releases
their GPU textures. Texture handles supplied to addImage are never destroyed by Canvas2D.

## Input and event routing

Pass Engine InputEvent values to handleEvent before updating/rendering the scene.
Mouse and normalized touch coordinates are converted to Canvas pixel coordinates. Multiple independent touch IDs can hold different widgets simultaneously. The
active pointer captures a pressed button until its matching release or focus loss; another
touch ID cannot release that press. Disabling/removing a parent cancels descendant focus
and pointer capture.

CanvasEvent handlers can be attached to any widget. Pointer enter/leave/move/down/up/cancel
and click events bubble from the target through its parent chain; captured pointer movement
continues to route to the pressed widget even when the pointer leaves its bounds. Returning
true marks the event handled and stops bubbling. Keyboard navigation supports Tab focus
traversal and Space activation for focusable buttons.
