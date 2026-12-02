import QtQuick
import QtQuick.Controls

// A choice between a few options that are all on show. Each option is
// {text, tip}; the one in use carries the accent.
Row {
    id: control
    property var options: []
    property int current: 0
    signal chosen(int index)

    Repeater {
        model: control.options
        Rectangle {
            required property var modelData
            required property int index
            readonly property bool active: index === control.current
            width: Math.floor(control.width / Math.max(1, control.options.length))
            height: 30
            radius: Math.min(4, theme.radius)
            color: active ? theme.accent : optionHover.hovered ? "#35353a" : "#2c2c2f"
            border.width: 1
            border.color: active ? Qt.darker(theme.accent, 1.15) : "#3a3a3e"

            Label {
                anchors.centerIn: parent
                text: modelData.text
                color: parent.active ? theme.accentForeground : "white"
                font.pixelSize: 12
                font.weight: Font.DemiBold
            }
            HoverHandler { id: optionHover; cursorShape: Qt.PointingHandCursor }
            TapHandler { onTapped: control.chosen(index) }
            Tip { text: modelData.tip || "" }
        }
    }
}
