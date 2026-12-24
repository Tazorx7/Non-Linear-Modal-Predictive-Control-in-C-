# Third-party notices

## MAVLink generated C headers

This project can fetch generated MAVLink C headers from
[mavlink/c_library_v2](https://github.com/mavlink/c_library_v2) at commit
`ab99df59c2f731e4c9bc799ffedfeca564ed9b2c`, generated from MAVLink source
commit `b319c0b4302c7bf8b842c6d9dd933458b7c2966a`. The headers are fetched only
when `NMPC_ENABLE_MAVLINK` is enabled. The MAVLink generator is not included.

The generated software is covered by the MIT exception in the
[MAVLink COPYING file](https://github.com/mavlink/mavlink/blob/b319c0b4302c7bf8b842c6d9dd933458b7c2966a/COPYING):

> Permission is hereby granted, free of charge, to any person obtaining a copy
> of the generated software (the "Generated Software"), to deal in the Generated
> Software without restriction, including without limitation the rights to use,
> copy, modify, merge, publish, distribute, sublicense, and/or sell copies of
> the Generated Software, and to permit persons to whom the Generated Software
> is furnished to do so, subject to the following conditions:
>
> The above copyright notice and this permission notice shall be included in
> all copies or substantial portions of the Generated Software.
>
> THE GENERATED SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
> EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
> MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN
> NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,
> DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR
> OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE GENERATED SOFTWARE
> OR THE USE OR OTHER DEALINGS IN THE GENERATED SOFTWARE.
