# OmniGaze Object-Detection Dataset Specification

## Purpose and scope

This specification defines the initial object-detection dataset for the OmniGaze Smart Assistive Vision System. The deployment scope includes both indoor and outdoor environments. The initial model input target is **192 × 192 pixels**, subject to the selected Seeed SSCMA workflow and its preprocessing requirements.

This document describes dataset conventions and collection recommendations. The image targets, class definitions, and split guidance below are project recommendations, not verified guarantees of model accuracy or hardware limits. The 192 × 192 target is a workflow target, not a guarantee that every object will be detectable at every distance. Verify the selected SSCMA training/export path before training or deployment.

## Initial classes

Use these exact class names and spelling in annotations and model label mapping:

| Category ID | Class name | Definition and annotation policy |
|---:|---|---|
| 1 | `person` | Annotate each visible human person, including a person partly hidden by another object. Do not annotate photographs, posters, statues, or mannequins as people. |
| 2 | `stairs` | Annotate a visible flight of stairs, whether viewed ascending or descending. Include the visible stair structure as one instance; do not create separate classes for direction, individual steps, or railings. Do not label floor patterns or ladders as stairs. |
| 3 | `doorway` | Annotate the visible passage/opening and its identifiable frame, including an open or partly open doorway. Do not annotate a closed door leaf by itself as a doorway. Do not label windows or wall openings that are not passages. |
| 4 | `furniture` | Annotate chairs and tables under this single class. Label each distinct chair or table as one instance. Do not split chairs and tables into separate categories in this dataset version. Other furniture types should remain unannotated unless the project updates this specification and relabels the dataset consistently. |
| 5 | `vehicle` | Annotate motor vehicles, including cars, vans, buses, and trucks. Do not annotate bicycles in this initial version; do not include people riding bicycles as vehicles. If motorcycles or other motorized vehicle types are in scope, include them consistently as `vehicle` and record that choice in the collection log. |

Annotate only objects belonging to these defined classes. Do not create a catch-all `obstacle` category. When an image contains multiple in-scope objects, annotate each one.

## Bounding-box rules

- Draw a tight, axis-aligned rectangle around the visible extent of each object. Do not estimate hidden portions behind occluders.
- Include the visible object itself, not an arbitrary surrounding margin or the entire scene region.
- For a partly occluded object, box only the visible portion when its class can still be identified reliably. Exclude an object when it is too ambiguous to assign consistently.
- Use one annotation per distinct object instance. For `stairs`, one annotation covers the visible flight, not each step.
- Apply the class definitions consistently across all splits. Do not change category based on distance, lighting, or whether the object is considered hazardous in a particular frame.
- Preserve the image dimensions and preprocessing transform associated with every annotation. If images are resized, cropped, or letterboxed, transform the boxes in the same way as the pixels.
- Review boxes for clipping, accidental inclusion of neighboring objects, and annotation omissions before accepting an image.

## COCO annotation format

Store object-detection labels as COCO instance annotations. Each JSON annotation file should include:

- `images`: records with unique `id`, relative `file_name`, `width`, and `height`.
- `annotations`: records with unique `id`, `image_id`, `category_id`, `bbox`, `area`, and `iscrowd`. Use `bbox: [x, y, width, height]` in pixel coordinates relative to the corresponding stored image. Set `area` to box width multiplied by box height. Use `iscrowd: 0` for the ordinary individual instances in this dataset.
- `categories`: records with stable `id`, exact `name`, and `supercategory` (for example, `object`).

Use the category IDs in the table above consistently in this specification and the dataset export. If the selected SSCMA tool requires category IDs to start at zero or otherwise remaps them, document the exported mapping and use it consistently in training, evaluation, deployment, and application code. Never assume a model target ID is a human-readable class name.

### Mapping to `grove_vision_ai.py`

The current `esp32/vision/grove_vision_ai.py` driver returns the model's numeric `target` ID and can optionally provide a `class_name` through an application-supplied mapping. Keep that mapping synchronized with the final model export's category/label order. For example, if the deployed model assigns target ID `0` to `person`, configure the driver mapping for `0` as `person`; do not blindly use the COCO IDs above unless the SSCMA export preserves those IDs. Record the final target-ID-to-name table with each model version. The driver does not infer category names from the dataset automatically.

## Collection diversity

Collect images that resemble the eventual camera viewpoint and use environments. Cover both indoor and outdoor settings across the dataset; class-specific proportions may differ naturally (for example, furniture is primarily indoor and vehicles are primarily outdoor). Do not force the same indoor/outdoor ratio for every class.

For each class, seek meaningful variation across:

- **Lighting:** indoor warm and cool lighting, daylight, shade, backlighting, and glare where relevant. Include ordinary usable low-light conditions if they are part of deployment; do not let one lighting condition dominate.
- **Distance and apparent size:** near, middle, and farther examples within the intended use range. Confirm that examples remain identifiable after the selected 192 × 192 preprocessing. Include small apparent sizes, but do not count repeated frames of an indistinguishable object as useful coverage.
- **View angle:** frontal and oblique views, different object orientations, and the intended installed camera viewpoint. The final camera mount/viewpoint should be verified and represented in collection.
- **Occlusion:** include clear examples and a range of partial occlusions by people, furniture, foliage, or other objects. Preserve consistent rules for whether partially visible objects are labeled.
- **Scene variation:** different buildings, rooms, streets, backgrounds, materials, seasons, and object appearances. Avoid collecting a class against only one background or from only one location.

Capture and annotate complete representative scenes. An image may contribute instances to more than one class. Avoid excessive near-duplicate images, especially adjacent video frames with nearly identical content.

## Image collection targets

These are recommended planning targets per class, not empirical minimums, statistical guarantees, or Seeed hardware requirements:

| Class | Initial target | Ideal target |
|---|---:|---:|
| `person` | 300 distinct positive images | 800–1,200 distinct positive images |
| `stairs` | 300 distinct positive images | 800–1,200 distinct positive images |
| `doorway` | 300 distinct positive images | 800–1,200 distinct positive images |
| `furniture` | 300 distinct positive images | 800–1,200 distinct positive images |
| `vehicle` | 300 distinct positive images | 800–1,200 distinct positive images |

Count distinct images/scenes containing an annotated instance, not the number of boxes. A single image can count toward multiple classes. Include representative background-only images and ensure in-scope objects in them are fully annotated. Review class and condition coverage before training; hitting a count alone does not establish dataset quality.

## Training, validation, and test splits

- Split by **recording session, physical location, or collection group**, not by randomly shuffling individual frames. Keep near-duplicate frames and burst captures together in one split.
- Where practical, reserve distinct rooms/buildings or outdoor locations for validation and test so those splits measure generalization to unseen scenes.
- Keep test images separate from training and model-selection decisions. Do not repeatedly tune against the test set.
- Track each image's source/session/location in a manifest so split membership can be audited. Do not include the same image under multiple filenames or in multiple splits.
- Check each split for class presence and useful environmental diversity. The split proportions are project choices; no particular ratio is asserted as a hardware or model requirement.

## Proposed directory structures

Keep unmodified captures in the raw area and place curated, annotated exports in a versioned processed area. These paths are a proposed organization; this specification does not create the folders.

```text
ai/datasets/
├── raw/
│   └── omnigaze_obstacles/
│       ├── indoor/
│       └── outdoor/
└── processed/
    └── omnigaze_obstacles_v1/
        ├── images/
        │   ├── train2017/
        │   ├── val2017/
        │   └── test2017/
        ├── annotations/
        │   ├── instances_train2017.json
        │   ├── instances_val2017.json
        │   └── instances_test2017.json
        ├── class_map.json
        └── split_manifest.csv
```

Keep the final deployed model's numeric target-ID mapping in `class_map.json` or an equivalent versioned artifact alongside the processed dataset. Keep split/source metadata in `split_manifest.csv` without moving near-duplicate captures between splits.

## Constraints and verification notes

- **Workflow target:** 192 × 192 is the initial input target. Confirm that the selected SSCMA model configuration, preprocessing, export, and deployed model use the same dimensions and transforms.
- **Recommendations:** class scope, bounding-box policy, image counts, diversity guidance, and split strategy are OmniGaze dataset recommendations. They are not verified hardware limits or guarantees of detection performance.
- **Not established here:** actual detection range, per-class accuracy, achievable frame rate, final camera mounting angle, and the exact numeric class-ID assignment produced by a future SSCMA export. These require the selected model workflow and, for deployment behavior, testing with the actual hardware.
