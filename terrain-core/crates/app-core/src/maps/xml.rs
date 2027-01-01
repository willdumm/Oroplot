//! What GPX and KML have in common.

use crate::Res;
use roxmltree::{Document, Error, Node};

/// Reads `text` with `read`, which gets the outermost element. Names of elements are compared without their namespace,
/// because files are often wrong about it.
pub fn parse<T>(text: &str, read: impl FnOnce(Node) -> Res<T>) -> Res<T> {
    let mut text = text.to_string();
    // Some programs use a prefix that they don't declare.
    for _ in 0..8 {
        let Err(Error::UnknownNamespace(prefix, _)) = Document::parse(&text) else { break };
        let Some(end) = root_name_end(&text) else { break };
        text.insert_str(end, &format!(" xmlns:{prefix}=\"unknown:{prefix}\""));
    }
    let doc = Document::parse(&text).map_err(|e| e.to_string())?;
    read(doc.root_element())
}

/// Where the name in the first tag ends.
fn root_name_end(text: &str) -> Option<usize> {
    let mut i = 0;
    loop {
        i += text[i..].find('<')? + 1;
        if text[i..].starts_with("!--") {
            i += text[i..].find("-->")?;
        } else if text[i..].starts_with(char::is_alphabetic) {
            return Some(i + text[i..].find(|c: char| c.is_whitespace() || c == '>' || c == '/')?);
        }
    }
}

pub fn is(node: Node, name: &str) -> bool {
    node.is_element() && node.tag_name().name() == name
}

pub fn kids<'a, 'b: 'a>(node: Node<'a, 'b>, name: &'static str) -> impl Iterator<Item = Node<'a, 'b>> {
    node.children().filter(move |n| is(*n, name))
}

pub fn kid<'a, 'b: 'a>(node: Node<'a, 'b>, name: &'static str) -> Option<Node<'a, 'b>> {
    kids(node, name).next()
}

/// The text of a child, empty if there is none.
pub fn text<'a, 'b: 'a>(node: Node<'a, 'b>, name: &'static str) -> &'a str {
    kid(node, name).and_then(|n| n.text()).unwrap_or("").trim()
}

/// `<name>text</name>`, or nothing without a text.
pub fn tag(name: &str, text: &str) -> String {
    if text.is_empty() {
        return String::new();
    }
    let mut out = format!("<{name}>");
    for c in text.chars() {
        match c {
            '&' => out += "&amp;",
            '<' => out += "&lt;",
            '>' => out += "&gt;",
            '\t' | '\n' => out.push(c),
            c if c.is_control() || matches!(c, '\u{fffe}' | '\u{ffff}') => {}
            c => out.push(c),
        }
    }
    out + &format!("</{name}>")
}
