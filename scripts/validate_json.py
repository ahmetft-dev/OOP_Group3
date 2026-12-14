import json
from pathlib import Path


def main():
    # Projenin ana klasörünü buluyoruz.
    project_root = Path(__file__).resolve().parent.parent

    # Okunacak dosyanın yolunu belirliyoruz.
    input_path = project_root / "data" / "scenarios" / "test.json"

    try:
        # JSON dosyasını açıp okuyoruz.
        with input_path.open("r", encoding="utf-8") as file:
            data = json.load(file)

    except FileNotFoundError:
        # Dosya bulunamazsa çalışır.
        print("Error: File not found")
        return

    except json.JSONDecodeError:
        # JSON formatı hatalıysa çalışır.
        print("Error: Invalid JSON format")
        return

    # Ana yapının sözlük olduğunu kontrol ediyoruz.
    if not isinstance(data, dict):
        print("Error: Expected a JSON object")
        return

    # Sürüm numarasını doğruluyoruz.
    if type(data.get("version")) is not int or data["version"] != 1:
        print("Error: Invalid version")
        return

    print("JSON validation successful!")
    print(data)


if __name__ == "__main__":
    main()
