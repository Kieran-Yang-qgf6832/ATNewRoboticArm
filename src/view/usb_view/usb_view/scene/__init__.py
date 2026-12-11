"""生成 MuJoCo 交接区散落堆叠场景。

两种输出:
  - 纯色版 scene.xml: 保持原始无纹理模型 (默认)
  - 纹理版 scene_textured.xml: 轻微程序化噪声纹理 + 双目相机, 供双目视觉识别使用

用法:
  python3 generate_scene.py            # 生成纯色 scene.xml + scene_render.png
  python3 generate_scene.py --textured # 生成纹理版 scene_textured.xml

对外保持原 `usb_view.scene` 模块的全部公开符号, 内部按 layout / xml / preview 拆分。
"""

from usb_view.scene.layout import (
    DEFAULT_SEED,
    HANDOVER_HALF,
    MARGIN,
    MAX_PILE_TOP,
    grid_position,
    legacy_place_blocks,
    make_entries,
    pile_grid_centers,
    place_blocks,
    place_blocks_near_far,
    sample_position,
    sky_grid_position,
    z_quat,
)
from usb_view.scene.preview import (
    OUT_PNG,
    OUT_TEXTURED_XML,
    OUT_XML,
    SEED,
    main,
    render_preview,
)
from usb_view.scene.xml import (
    CAM_POS,
    CAM_TARGET,
    GROUND_PLANE_Z,
    HEIGHT,
    TEXTURE_DIR,
    TEXTURES_DIR,
    WIDTH,
    block_xml,
    build_xml,
    create_noise_textures,
    ensure_textured_scene,
    material_assets,
    save_xml,
    stereo_camera_xml,
)