
"""Dynamic parser for the TwoGrip TG-200 IODD XML."""

import xml.etree.ElementTree as ET


def local_name(tag):
    """Remove an XML namespace from a tag."""
    return tag.split("}")[-1]


class IODDParser:
    def __init__(self, xml_path):
        self.xml_path = xml_path
        self.root = ET.parse(xml_path).getroot()
        self.texts = self._read_texts()

    def _read_texts(self):
        texts = {}
        for element in self.root.iter():
            if local_name(element.tag) == "Text":
                text_id = element.attrib.get("id")
                value = element.attrib.get("value")
                if text_id:
                    texts[text_id] = value
        return texts

    def _find_text(self, element):
        for child in element:
            if local_name(child.tag) == "Name":
                text_id = child.attrib.get("textId")
                return self.texts.get(text_id, text_id)
        return None

    def get_process_data(self, direction):
        """Extract command or status bit mappings."""
        section_name = f"ProcessData{direction}"
        result = {}

        for element in self.root.iter():
            if local_name(element.tag) != section_name:
                continue

            for item in element.iter():
                if local_name(item.tag) == "RecordItem":
                    offset = item.attrib.get("bitOffset")
                    name = self._find_text(item)

                    if offset is not None and name:
                        result[name] = int(offset)

        return result

    def get_parameters(self):
        """Extract device parameters and access permissions."""
        parameters = {}

        for element in self.root.iter():
            if local_name(element.tag) != "Variable":
                continue

            index = element.attrib.get("index")
            if index is None:
                continue

            parameters[self._find_text(element) or element.attrib.get("id")] = {
                "index": int(index),
                "access": element.attrib.get("accessRights"),
                "default": element.attrib.get("defaultValue"),
            }

        return parameters

    def summary(self):
        return {
            "commands": self.get_process_data("Out"),
            "statuses": self.get_process_data("In"),
            "parameters": self.get_parameters(),
        }


if __name__ == "__main__":
    import json
    import sys

    if len(sys.argv) != 2:
        print("Usage: python iodd_parser.py path/to/device.xml")
        sys.exit(1)

    parser = IODDParser(sys.argv[1])
    print(json.dumps(parser.summary(), indent=4))
