"""Settings dialogs: site location and the vehicle library."""

from __future__ import annotations

import random
import re

from PySide6.QtCore import QRegularExpression, Qt
from PySide6.QtGui import QRegularExpressionValidator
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

# Made-up examples shown in grey in the empty Location fields; never saved.
EXAMPLE_STREETS = ("Banksia Street", "Wattle Avenue", "Harbour Road", "Station Street", "Hillcrest Parade",
                   "Kowhai Road", "Orchard Lane", "Bayview Terrace")
EXAMPLE_TOWNS = {
    "Australia": (("Newtown", "2042"), ("Brunswick", "3056"), ("Paddington", "4064"), ("Norwood", "5067")),
    "New Zealand": (("Ponsonby", "1011"), ("Petone", "5012"), ("Riccarton", "8011"), ("Tawa", "5028")),
}


def example_site(country: str) -> dict:
    """A random made-up address, lot and deposited plan to show the format wanted."""
    town, postcode = random.choice(EXAMPLE_TOWNS[country])
    return {"street": f"{random.randint(2, 180)} {random.choice(EXAMPLE_STREETS)}", "locality": town,
            "postcode": postcode, "lot": str(random.randint(1, 60)), "dp": str(random.randint(10000, 999999))}


def split_lot_plan(site: dict) -> tuple[str, str]:
    """(lot, plan); older projects kept both in one field, such as "Lot 12 DP 34567"."""
    lot, plan = site.get("lot", "").strip(), site.get("dp", "").strip()
    if not plan:
        found = re.fullmatch(r"(?:lot\s*)?(\w+)[\s,/]+((?:DP|SP|RP|LP|PS|CP)\s*\w+)", lot, re.IGNORECASE)
        if found:
            lot, plan = found.group(1), found.group(2)
    return lot, plan


def format_lot_plan(site: dict | None) -> str:
    """The legal description, such as "Lot 12 DP 34567"."""
    lot, plan = split_lot_plan(site or {})
    if lot and not lot.lower().startswith("lot"):
        lot = f"Lot {lot}"
    if plan.isdigit():
        plan = f"DP {plan}"
    return " ".join(v for v in (lot, plan) if v)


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
        self.locality = QLineEdit(site.get("locality", ""))
        self.region = QComboBox()
        self.region.setEditable(True)
        self.postcode = QLineEdit(site.get("postcode", ""))
        self.postcode.setMaxLength(4)
        self.postcode.setValidator(QRegularExpressionValidator(QRegularExpression(r"\d{0,4}"), self))
        lot, plan = split_lot_plan(site)
        self.lot = QLineEdit(lot)
        self.dp = QLineEdit(plan)
        self.locality_label = QLabel()
        self.region_label = QLabel()
        form.addRow("Country", self.country)
        form.addRow("Street address", self.street)
        form.addRow(self.locality_label, self.locality)
        form.addRow(self.region_label, self.region)
        form.addRow("Postcode", self.postcode)
        form.addRow("Lot no.", self.lot)
        form.addRow("Deposited plan (DP)", self.dp)
        note = QLabel("The grey text is only an example. Australia and New Zealand are supported. The address is saved with the project for reports.")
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
        example = example_site(country)
        for key in ("street", "locality", "postcode", "lot", "dp"):
            getattr(self, key).setPlaceholderText(f"e.g. {example[key]}")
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
            "dp": self.dp.text().strip(),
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
