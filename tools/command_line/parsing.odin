package command_line

Admission :: enum u8
{
	Ok,
	Invalid,
}

parse_integer :: proc(value: string) -> (int, Admission)
{
	if len(value) == 0
	{
		return 0, .Invalid;
	}
	result := 0;
	for c in value
	{
		if c < '0' || c > '9' || result > (int(max(i32)) - int(c - '0')) / 10
		{
			return 0, .Invalid;
		}
		result = result * 10 + int(c - '0');
	}
	return result, .Ok;
}

parse_positive_integers :: proc(value: string, target: []int) -> Admission
{
	remaining := value;
	for &component, index in target
	{
		part, tail, found := split_once(remaining, ',');
		if (found == .Ok) != (index < len(target) - 1)
		{
			return .Invalid;
		}
		status: Admission;
		component, status = parse_integer(part);
		if status != .Ok || component <= 0
		{
			return .Invalid;
		}
		remaining = tail;
	}
	return .Ok;
}

split_once :: proc(value: string, separator: byte) -> (string, string, Admission)
{
	for c, index in transmute([]byte)value
	{
		if c == separator
		{
			return value[:index], value[index+1:], .Ok;
		}
	}
	return value, "", .Invalid;
}

parse_positive_integer :: proc "contextless" (value: string) -> (int, Admission)
{
	if len(value) == 0
	{
		return 0, .Invalid;
	}
	result := 0;
	for character in value
	{
		if character < '0' || character > '9'
		{
			return 0, .Invalid;
		}
		digit := int(character - '0');
		if result > (max(int) - digit) / 10
		{
			return 0, .Invalid;
		}
		result = result * 10 + digit;
	}
	if result <= 0
	{
		return 0, .Invalid;
	}
	return result, .Ok;
}
