import json
from pathlib import Path


def main():
    # Geçici test verisi oluşturuyoruz.
    sample = {
        "version": 1,
        "name": "example"
    }

    # Projenin ana klasörünü buluyoruz.
    project_root = Path(__file__).resolve().parent.parent

    # JSON dosyasının kaydedileceği konumu belirliyoruz.
    output_path = project_root / "data" / "scenarios" / "test.json"

    # Hedef klasör yoksa oluşturuyoruz.
    output_path.parent.mkdir(parents=True, exist_ok=True)

    # JSON verisini dosyaya yazıyoruz.
    with output_path.open("w", encoding="utf-8") as file:
        json.dump(sample, file, indent=4)

    # İşlemin sonucunu terminalde gösteriyoruz.
    print(f"JSON file created: {output_path}")


if __name__ == "__main__":
    main()
