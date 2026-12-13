from pathlib import Path
from PIL import Image, ImageDraw, ImageFont


def build_gazebo_medicine_box(
    model_name: str = "medicine_box_paracetamol",
    drug_title: str = "PARACETAMOL",
    dosage: str = "750 mg - 20 comprimidos",
) -> Path:
    model_dir = Path.home() / ".gazebo" / "models" / model_name
    tex_dir = model_dir / "materials" / "textures"
    mat_dir = model_dir / "materials" / "scripts"
    tex_dir.mkdir(parents=True, exist_ok=True)
    mat_dir.mkdir(parents=True, exist_ok=True)

    # 1. Gera textura PNG legível para o OCR (1024x680)
    w, h = 1024, 680
    img = Image.new("RGB", (w, h), color=(248, 250, 252))
    draw = ImageDraw.Draw(img)

    # Faixa superior azul-farmacêutico e faixa vermelha de tarja
    draw.rectangle([0, 0, w, 130], fill=(20, 90, 175))
    draw.rectangle([0, 500, w, 585], fill=(210, 35, 45))

    try:
        font_lg = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 86)
        font_md = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 44)
        font_sm = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 34)
    except OSError:
        font_lg = ImageFont.load_default()
        font_md = font_lg
        font_sm = font_lg

    draw.text((48, 42), "MED-LAB GENERICO", fill=(255, 255, 255), font=font_sm)
    draw.text((48, 215), drug_title, fill=(15, 23, 42), font=font_lg)
    draw.text((52, 335), dosage, fill=(51, 65, 85), font=font_md)
    draw.text((48, 520), "VENDA SOB PRESCRICAO MEDICA", fill=(255, 255, 255), font=font_sm)

    tex_path = tex_dir / "med_box_front.png"
    img.save(tex_path)

    # 2. Material Ogre/Gazebo
    material_txt = f"""material MedBox/FrontLabel
{{
  technique
  {{
    pass
    {{
      ambient 0.85 0.85 0.85 1.0
      diffuse 0.95 0.95 0.95 1.0
      specular 0.1 0.1 0.1 1.0 12.5
      texture_unit
      {{
        texture med_box_front.png
        filtering trilinear
      }}
    }}
  }}
}}
"""
    (mat_dir / "med_box.material").write_text(material_txt, encoding="utf-8")

    # 3. model.config
    config_xml = f"""<?xml version="1.0"?>
<model>
  <name>{model_name}</name>
  <version>1.0</version>
  <sdf version="1.6">model.sdf</sdf>
  <author>
    <name>LaR Kinova NBV</name>
    <email>lar@lab.local</email>
  </author>
  <description>Caixa de medicamento com rotulo frontal para teste de OCR e NBV no Gazebo.</description>
</model>
"""
    (model_dir / "model.config").write_text(config_xml, encoding="utf-8")

    # 4. model.sdf (caixa principal 13x5x8.5 cm + painel frontal texturizado em -Y)
    sdf_xml = f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{model_name}">
    <static>false</static>
    <link name="box_link">
      <inertial>
        <mass>0.12</mass>
        <inertia>
          <ixx>0.0001</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>0.0002</iyy><iyz>0</iyz>
          <izz>0.0002</izz>
        </inertia>
      </inertial>

      <collision name="collision">
        <geometry>
          <box><size>0.13 0.05 0.085</size></box>
        </geometry>
      </collision>

      <visual name="body_visual">
        <geometry>
          <box><size>0.13 0.05 0.085</size></box>
        </geometry>
        <material>
          <script>
            <uri>file://media/materials/scripts/gazebo.material</uri>
            <name>Gazebo/White</name>
          </script>
        </material>
      </visual>

      <visual name="front_label_visual">
        <pose>0 -0.0253 0 0 0 0</pose>
        <geometry>
          <box><size>0.128 0.0008 0.083</size></box>
        </geometry>
        <material>
          <script>
            <uri>model://{model_name}/materials/scripts</uri>
            <uri>model://{model_name}/materials/textures</uri>
            <name>MedBox/FrontLabel</name>
          </script>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""
    (model_dir / "model.sdf").write_text(sdf_xml, encoding="utf-8")
    print(f"Modelo Gazebo criado em: {model_dir}")
    return model_dir


if __name__ == "__main__":
    build_gazebo_medicine_box()
