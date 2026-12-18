# Reconstructed main floor materials

The occupancy survey defines the floor plan. The layout YAML identifies video-informed features and estimated heights. Surface colours, tile dimensions, upholstery, plant shapes, light positions and intensities are illustrative choices. Isaac Sim renders the surveyed geometry as a self-contained OpenUSD stage with RTX materials and area lights. Photometric accuracy, depth-camera noise, and transfer to the physical robot require separate measurements.

## Corridor video reference

`Video_20261124_085959_788.mp4` informed the square café tables and stools, planter fascia, restroom trim and lobby lighting. The occupancy survey supplies the dimensions and collision alignment. The veneer and tile materials use colour-balanced versions of the CC0 scans below, with tile joints and grain adjusted to match the footage. The restroom plaques are drawn pictograms based on the reference.

| Bundled texture | Video reference |
| --- | --- |
| `vending_stock.png` | Rectified display windows at 00:22. The drinks machine uses its unobstructed upper rows. |
| `service_windows.png` | Rectified service counter glazing at 00:49. |
| `entrance_vestibule.png` | Rectified frosted entrance glazing and vestibule at 01:04. |
| `portrait_cafe.png`, `portrait_secretariat.png` | Wall-length portrait and text panels at 00:25 and 00:41–43 of the corridor survey. |
| `hose_cabinet.png`, `fire_signs.png`, `cylinder_label.png` | Reel cabinet at 00:19 and extinguisher label at 01:11 of `IMG_2933.MOV`, with the group of signs from the corridor survey at 00:37. |
| `exhibition_project.png`, `exhibition_board.png` | Two exhibition panels behind the sofas, rectified from 00:00 and 00:07 of `IMG_2933.MOV`. |

The wall offsets and stair profiles were estimated relative to the surveyed recesses, the end of the service counter and the planter. The wall graphics preserve the perspective-corrected video detail available in those views.

The photos are applied to flat surfaces behind modeled frames. Their lighting and perspective reflect the camera footage. Heights, finishes and light levels are visual estimates.

## Photographic colour maps

Poly Haven publishes these surface scans under [CC0](https://polyhaven.com/license). The file names below identify the processed maps bundled with the simulation. The bundled albedo textures were prepared from verified 2K JPGs. They were resampled and colour-balanced, and a staggered grout pattern was added to the terrazzo.

| Bundled map | Original material |
| --- | --- |
| terrazzo.png | [Terrazzo Tiles](https://polyhaven.com/a/terrazzo_tiles) |
| veneer.png | [Wood Table 001](https://polyhaven.com/a/wood_table_001) |
| plaster.png | [Painted Plaster Wall](https://polyhaven.com/a/painted_plaster_wall) |
| weave.png | [Fabric Pattern 07](https://polyhaven.com/a/fabric_pattern_07) |
| stone.png | [Brushed Concrete](https://polyhaven.com/a/brushed_concrete) |
| soil.png | [Farm Soil](https://polyhaven.com/a/farm_soil) |
| bark.png | [Palm Tree Bark](https://polyhaven.com/a/palm_tree_bark) |

The sofa upholstery uses the 1K colour map from ambientCG's [Fabric 082 A](https://ambientcg.com/view?id=Fabric082A), distributed under CC0 and bundled as `sofa_fabric.png`. The RGB colour map is converted to PNG and tinted in the scene material.

## Lounge and vending furnishings

The furnished layout has three snack and drinks machines, one coffee dispenser and three facing pairs of sofas. Five high tables with four stools each occupy the café area, and three low tables sit between the sofas. The display artwork in `machine_controls.png` shows illustrative drink selections and prices.

## Original synthetic atlas

`mainfloor_inserts.png` is the OpenAI ImageGen atlas used for vending, office and entrance surfaces in the earlier scene. The original atlas is kept as a record of that version.

Generation prompt

> A photorealistic texture atlas for an architectural robotics simulation. Landscape 3:2 canvas split exactly into three horizontal strips of equal height, edge to edge, no margins, no captions or borders. Upper third: a straight-on rectified frontal view of the stocked interior of four adjacent snack vending cabinets, continuous dense rows of individually wrapped recognizable colorful snack bags, bottles and cans on dark shelves with steel spiral coils, stainless shelf lips, no people, no brand logos, no controls or machine frame. Middle third: straight-on eye-level view into an empty modern Spanish university administration office from a service counter: warm oak shelving, blue archival folders, black monitors and small desk lamp, soft indoor light. No glass, mullions or frame in front. Lower third: realistic view out toward a quiet contemporary northern Spanish campus courtyard with paving, ornamental deciduous trees, distant low masonry academic building and overcast sky, taken from eye level. No doorway or frame, no people, no vehicles. All three strips independent photographic plates intended for use on flat UV mapped background surfaces, evenly exposed, natural muted colours and realistic fine detail. No perspective tilt, no lens distortion, no illustrative style.
