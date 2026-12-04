"""Simulasyon dunyasindaki bilinen nesnelerin konum bilgisi.

Bu koordinatlar, rover_description paketindeki arena.sdf dosyasinda
tanimli <pose> degerleriyle elle eslestirilmistir. Robotun henuz bir
kamerasi/goruntu isleme yetenegi olmadigi icin LLM'e "dunyayi onceden
biliyormus gibi" davranma imkani veriyoruz. Kamera eklendiginde bu
dosyanin yerini gercek zamanli algilama alacak.
"""

KNOWN_OBJECTS = {
    "red_box": {"x": 2.5, "y": 1.2, "label_tr": "kirmizi kutu"},
    "blue_box": {"x": 2.5, "y": -1.5, "label_tr": "mavi kutu"},
    "green_cylinder": {"x": -1.8, "y": 2.0, "label_tr": "yesil silindir"},
}


def describe_objects_for_prompt() -> str:
    """LLM'e sistem mesaji icinde verilecek, insan okunur nesne listesi."""
    lines = []
    for name, info in KNOWN_OBJECTS.items():
        lines.append(f"- {info['label_tr']} ({name}): x={info['x']}, y={info['y']}")
    return "\n".join(lines)
