"""Project setup dialogs: site location and the vehicle library."""

from __future__ import annotations

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QAbstractItemView,
    QComboBox,
    QDialog,
    QDialogButtonBox,
    QFormLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
)

USER_LIBRARY_SOURCE = "User vehicle library"

COUNTRIES = ("Australia", "New Zealand")
REGIONS = {
    "Australia": ("NSW", "VIC", "QLD", "SA", "WA", "TAS", "ACT", "NT"),
    "New Zealand": (
        "Northland", "Auckland", "Waikato", "Bay of Plenty", "Gisborne", "Hawke's Bay", "Taranaki",
        "Manawatū-Whanganui", "Wellington", "Tasman", "Nelson", "Marlborough", "West Coast",
        "Canterbury", "Otago", "Southland", "Chatham Islands",
    ),
}
SITE_FIELDS = ("country", "street", "locality", "region", "postcode", "lot")


def format_site_address(site: dict | None) -> str:
    if not site:
        return ""
    street = site.get("street", "").strip()
    locality = " ".join(v for v in (site.get("locality", "").strip(), site.get("region", "").strip(),
                                    site.get("postcode", "").strip()) if v)
    return ", ".join(v for v in (street, locality, site.get("country", "").strip()) if v)


class LocationDialog(QDialog):
    """Country and site address of the project, kept for reports."""

    def __init__(self, parent, site: dict | None) -> None:
        super().__init__(parent)
        self.setWindowTitle("Project location")
        self.setMinimumWidth(420)
        site = dict(site or {})
        form = QFormLayout(self)
        self.country = QComboBox()
        self.country.addItems(COUNTRIES)
        self.country.setCurrentIndex(max(0, self.country.findText(site.get("country", "Australia"))))
        self.street = QLineEdit(site.get("street", ""))
        self.street.setPlaceholderText("e.g. 21 Winifred Avenue")
        self.locality = QLineEdit(site.get("locality", ""))
        self.region = QComboBox()
        self.region.setEditable(True)
        self.postcode = QLineEdit(site.get("postcode", ""))
        self.postcode.setMaxLength(4)
        self.postcode.setInputMask("9999;")
        self.lot = QLineEdit(site.get("lot", ""))
        self.lot.setPlaceholderText("Optional, e.g. Lot 12 DP 34567")
        self.locality_label = QLabel()
        self.region_label = QLabel()
        form.addRow("Country", self.country)
        form.addRow("Street address", self.street)
        form.addRow(self.locality_label, self.locality)
        form.addRow(self.region_label, self.region)
        form.addRow("Postcode", self.postcode)
        form.addRow("Lot / plan", self.lot)
        note = QLabel("Australia and New Zealand are supported. The address is saved with the project for reports.")
        note.setWordWrap(True)
        note.setStyleSheet("color: #838c92;")
        form.addRow(note)
        self.buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel)
        self.buttons.accepted.connect(self.accept)
        self.buttons.rejected.connect(self.reject)
        form.addRow(self.buttons)
        self.country.currentIndexChanged.connect(self._country_changed)
        self._country_changed()
        if site.get("region"):
            self.region.setCurrentText(site["region"])
        self.street.textChanged.connect(self._validate)
        self._validate()

    def _country_changed(self, *_args) -> None:
        country = self.country.currentText()
        current = self.region.currentText()
        self.region.clear()
        self.region.addItems(REGIONS[country])
        if current in REGIONS[country]:
            self.region.setCurrentText(current)
        self.locality_label.setText("Suburb" if country == "Australia" else "Suburb / town")
        self.region_label.setText("State / territory" if country == "Australia" else "Region")

    def _validate(self, *_args) -> None:
        ok = self.buttons.button(QDialogButtonBox.StandardButton.Ok)
        ok.setEnabled(bool(self.street.text().strip()))

    def site(self) -> dict:
        return {
            "country": self.country.currentText(),
            "street": self.street.text().strip(),
            "locality": self.locality.text().strip(),
            "region": self.region.currentText().strip(),
            "postcode": self.postcode.text().strip(),
            "lot": self.lot.text().strip(),
        }


class VehicleLibraryDialog(QDialog):
    """Every vehicle loaded in the system; choose one to use it."""

    COLUMNS = ("Vehicle", "Type", "Length (m)", "Width (m)", "Template", "Source")

    def __init__(self, parent, vehicles: dict, geometries: dict, current_id=None) -> None:
        super().__init__(parent)
        self.setWindowTitle("Vehicle library")
        self.resize(820, 460)
        self.chosen_id: str | None = None
        layout = QVBoxLayout(self)
        intro = QLabel(f"{len(vehicles)} vehicles loaded. Double-click a vehicle, or select it and "
                       "choose Use vehicle, to make it the design vehicle.")
        intro.setWordWrap(True)
        layout.addWidget(intro)
        self.table = QTableWidget(len(vehicles), len(self.COLUMNS))
        self.table.setHorizontalHeaderLabels(self.COLUMNS)
        self.table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.verticalHeader().hide()
        self.ids: list[str] = []
        for row, vehicle in enumerate(vehicles.values()):
            geometry = geometries.get(vehicle.id)
            units = len(geometry.units) if geometry is not None else 0
            kind = ("Rigid" if units <= 1 else f"Combination · {units} units") if geometry else "Rigid preview"
            values = (vehicle.name, kind, f"{vehicle.length_m:.2f}", f"{vehicle.width_m:.2f}",
                      "Yes" if geometry is not None else "No", vehicle.source)
            for column, value in enumerate(values):
                item = QTableWidgetItem(value)
                if column in (2, 3):
                    item.setTextAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
                self.table.setItem(row, column, item)
            self.ids.append(vehicle.id)
            if vehicle.id == current_id:
                self.table.selectRow(row)
        header = self.table.horizontalHeader()
        header.setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(5, QHeaderView.ResizeMode.Stretch)
        self.table.doubleClicked.connect(lambda _index: self._use())
        layout.addWidget(self.table, 1)
        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Close)
        self.use_button = buttons.addButton("Use vehicle", QDialogButtonBox.ButtonRole.AcceptRole)
        self.use_button.clicked.connect(self._use)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def _use(self) -> None:
        row = self.table.currentRow()
        if 0 <= row < len(self.ids):
            self.chosen_id = self.ids[row]
            self.accept()
