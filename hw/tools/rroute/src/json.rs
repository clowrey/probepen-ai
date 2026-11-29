use std::collections::BTreeMap;

#[derive(Debug, Clone)]
pub enum Json {
    Null,
    Bool(bool),
    Num(f64),
    Str(String),
    Arr(Vec<Json>),
    Obj(BTreeMap<String, Json>),
}

impl Json {
    pub fn as_str(&self) -> Option<&str> {
        match self {
            Json::Str(s) => Some(s),
            _ => None,
        }
    }
    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Json::Num(v) => Some(*v),
            _ => None,
        }
    }
    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Json::Bool(b) => Some(*b),
            _ => None,
        }
    }
    pub fn as_arr(&self) -> Option<&[Json]> {
        match self {
            Json::Arr(a) => Some(a),
            _ => None,
        }
    }
    pub fn as_obj(&self) -> Option<&BTreeMap<String, Json>> {
        match self {
            Json::Obj(o) => Some(o),
            _ => None,
        }
    }
    pub fn get(&self, k: &str) -> Option<&Json> {
        self.as_obj()?.get(k)
    }
}

pub fn parse_json(src: &str) -> Result<Json, String> {
    let bytes = src.as_bytes();
    let mut pos = 0usize;
    let val = parse_val(bytes, &mut pos)?;
    skip_ws(bytes, &mut pos);
    if pos != bytes.len() {
        return Err(format!("trailing bytes at {pos}"));
    }
    Ok(val)
}

fn skip_ws(b: &[u8], pos: &mut usize) {
    while *pos < b.len() && matches!(b[*pos], b' ' | b'\t' | b'\r' | b'\n') {
        *pos += 1;
    }
}

fn parse_val(b: &[u8], pos: &mut usize) -> Result<Json, String> {
    skip_ws(b, pos);
    if *pos >= b.len() {
        return Err("unexpected EOF".into());
    }
    match b[*pos] {
        b'n' => {
            if b[*pos..].starts_with(b"null") {
                *pos += 4;
                Ok(Json::Null)
            } else {
                Err(format!("invalid literal at {}", *pos))
            }
        }
        b't' => {
            if b[*pos..].starts_with(b"true") {
                *pos += 4;
                Ok(Json::Bool(true))
            } else {
                Err(format!("invalid literal at {}", *pos))
            }
        }
        b'f' => {
            if b[*pos..].starts_with(b"false") {
                *pos += 5;
                Ok(Json::Bool(false))
            } else {
                Err(format!("invalid literal at {}", *pos))
            }
        }
        b'"' => Ok(Json::Str(parse_str(b, pos)?)),
        b'[' => parse_arr(b, pos),
        b'{' => parse_obj(b, pos),
        b'-' | b'0'..=b'9' => parse_num(b, pos),
        c => Err(format!("unexpected byte {} at {}", c as char, *pos)),
    }
}

fn parse_str(b: &[u8], pos: &mut usize) -> Result<String, String> {
    *pos += 1;
    let start = *pos;
    let mut has_escape = false;
    while *pos < b.len() {
        match b[*pos] {
            b'"' => {
                let slice = &b[start..*pos];
                *pos += 1;
                if !has_escape {
                    return String::from_utf8(slice.to_vec()).map_err(|e| e.to_string());
                }
                return unescape_str(slice);
            }
            b'\\' => {
                has_escape = true;
                *pos += 2;
            }
            _ => *pos += 1,
        }
    }
    Err("unterminated string".into())
}

fn unescape_str(slice: &[u8]) -> Result<String, String> {
    let mut out = String::with_capacity(slice.len());
    let mut i = 0;
    while i < slice.len() {
        if slice[i] == b'\\' && i + 1 < slice.len() {
            i += 1;
            match slice[i] {
                b'"' => out.push('"'),
                b'\\' => out.push('\\'),
                b'/' => out.push('/'),
                b'b' => out.push('\x08'),
                b'f' => out.push('\x0c'),
                b'n' => out.push('\n'),
                b'r' => out.push('\r'),
                b't' => out.push('\t'),
                b'u' if i + 4 < slice.len() => {
                    let hex = std::str::from_utf8(&slice[i + 1..i + 5]).map_err(|e| e.to_string())?;
                    let code = u32::from_str_radix(hex, 16).map_err(|e| e.to_string())?;
                    if let Some(ch) = char::from_u32(code) {
                        out.push(ch);
                    }
                    i += 4;
                }
                c => out.push(c as char),
            }
            i += 1;
        } else {
            let s = std::str::from_utf8(&slice[i..]).map_err(|e| e.to_string())?;
            let ch = s.chars().next().unwrap();
            out.push(ch);
            i += ch.len_utf8();
        }
    }
    Ok(out)
}

fn parse_num(b: &[u8], pos: &mut usize) -> Result<Json, String> {
    let start = *pos;
    while *pos < b.len()
        && matches!(
            b[*pos],
            b'-' | b'+' | b'.' | b'e' | b'E' | b'0'..=b'9'
        )
    {
        *pos += 1;
    }
    let s = std::str::from_utf8(&b[start..*pos]).map_err(|e| e.to_string())?;
    let v: f64 = s.parse().map_err(|e| format!("bad number {s}: {e}"))?;
    Ok(Json::Num(v))
}

fn parse_arr(b: &[u8], pos: &mut usize) -> Result<Json, String> {
    *pos += 1;
    let mut out = Vec::new();
    skip_ws(b, pos);
    if *pos < b.len() && b[*pos] == b']' {
        *pos += 1;
        return Ok(Json::Arr(out));
    }
    loop {
        out.push(parse_val(b, pos)?);
        skip_ws(b, pos);
        if *pos >= b.len() {
            return Err("unterminated array".into());
        }
        match b[*pos] {
            b',' => *pos += 1,
            b']' => {
                *pos += 1;
                return Ok(Json::Arr(out));
            }
            c => return Err(format!("unexpected {} in array at {}", c as char, *pos)),
        }
    }
}

fn parse_obj(b: &[u8], pos: &mut usize) -> Result<Json, String> {
    *pos += 1;
    let mut out = BTreeMap::new();
    skip_ws(b, pos);
    if *pos < b.len() && b[*pos] == b'}' {
        *pos += 1;
        return Ok(Json::Obj(out));
    }
    loop {
        skip_ws(b, pos);
        if *pos >= b.len() || b[*pos] != b'"' {
            return Err(format!("expected key at {}", *pos));
        }
        let k = parse_str(b, pos)?;
        skip_ws(b, pos);
        if *pos >= b.len() || b[*pos] != b':' {
            return Err(format!("expected ':' at {}", *pos));
        }
        *pos += 1;
        let v = parse_val(b, pos)?;
        out.insert(k, v);
        skip_ws(b, pos);
        if *pos >= b.len() {
            return Err("unterminated object".into());
        }
        match b[*pos] {
            b',' => *pos += 1,
            b'}' => {
                *pos += 1;
                return Ok(Json::Obj(out));
            }
            c => return Err(format!("unexpected {} in object at {}", c as char, *pos)),
        }
    }
}

pub fn escape_json_str(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}
