//! `#[derive(Device)]`: see the `femu-bus` crate documentation.

#![forbid(unsafe_code)]

use proc_macro::TokenStream;
use proc_macro2::TokenStream as Tokens;
use quote::{format_ident, quote};
use syn::parse::{Parse, ParseStream};
use syn::{Data, DeriveInput, Error, Expr, Fields, Ident, Result, Token, Type, parse_macro_input};

/// `name` or `name = value`, after the leading offset.
struct Options(Vec<(Ident, Option<Expr>)>);

struct Args {
    offset: Expr,
    options: Options,
}

impl Parse for Args {
    fn parse(input: ParseStream) -> Result<Self> {
        let offset = input.parse()?;
        let mut options = Vec::new();
        while input.parse::<Option<Token![,]>>()?.is_some() && !input.is_empty() {
            let name: Ident = input.parse()?;
            let value = match input.parse::<Option<Token![=]>>()? {
                Some(_) => Some(input.parse()?),
                None => None,
            };
            options.push((name, value));
        }
        Ok(Self {
            offset,
            options: Options(options),
        })
    }
}

impl Parse for Options {
    fn parse(input: ParseStream) -> Result<Self> {
        let mut options = Vec::new();
        while !input.is_empty() {
            let name: Ident = input.parse()?;
            input.parse::<Token![=]>()?;
            options.push((name, Some(input.parse()?)));
            input.parse::<Option<Token![,]>>()?;
        }
        Ok(Self(options))
    }
}

impl Options {
    /// Removes and returns the value of `name = value`.
    fn value(&mut self, name: &str) -> Result<Option<Expr>> {
        match self.0.iter().position(|(ident, _)| ident == name) {
            None => Ok(None),
            Some(at) => match self.0.remove(at) {
                (_, Some(value)) => Ok(Some(value)),
                (ident, None) => Err(Error::new(ident.span(), format!("`{name}` needs a value"))),
            },
        }
    }

    /// Removes the bare option `name` and says whether it was there.
    fn flag(&mut self, name: &str) -> Result<bool> {
        match self.0.iter().position(|(ident, _)| ident == name) {
            None => Ok(false),
            Some(at) => match self.0.remove(at) {
                (_, None) => Ok(true),
                (ident, Some(_)) => {
                    Err(Error::new(ident.span(), format!("`{name}` takes no value")))
                }
            },
        }
    }

    fn finish(self) -> Result<()> {
        match self.0.first() {
            Some((ident, _)) => Err(Error::new(ident.span(), "unknown option")),
            None => Ok(()),
        }
    }
}

/// One `#[reg]` or `#[block]` field, as the code generated for it.
struct Member {
    name: Ident,
    /// Associated constants holding its offset and length in bytes.
    at: Ident,
    len: Ident,
    constants: Tokens,
    read: Tokens,
    write: Tokens,
    /// Answers `storage_only` for a nested device. A register never is.
    storage: Option<Tokens>,
    describe: Tokens,
    reset: Tokens,
}

fn register(index: usize, field: &syn::Field, args: Args) -> Result<Member> {
    let name = field.ident.clone().expect("named field");
    let label = name.to_string();
    let (at_const, len_const) = (format_ident!("AT_{index}"), format_ident!("LEN_{index}"));
    let (at, len) = (&quote!(Self::#at_const), &quote!(Self::#len_const));
    let Args {
        offset,
        mut options,
    } = args;
    let read_only = options.flag("ro")?;
    let mask = options.value("mask")?;
    let w1c = options.value("w1c")?;
    let reset = options.value("reset")?;
    let read_hook = options.value("read")?;
    let write_hook = options.value("write")?;
    let name_hook = options.value("name")?;
    // While the lock expression holds, writes change nothing.
    let unlocked = match options.value("lock")? {
        Some(lock) => quote!(!(#lock)),
        None => quote!(true),
    };
    options.finish()?;

    // An array of registers is laid out back to back.
    let (element, count) = match &field.ty {
        Type::Array(array) => (&*array.elem, Some(&array.len)),
        ty => (ty, None),
    };
    let size = quote!(<<#element as ::femu_bus::Register>::Value as ::femu_bus::Word>::BYTES);
    let value = quote!(<<#element as ::femu_bus::Register>::Value as ::femu_bus::Word>);
    let word_ty = quote!(<#element as ::femu_bus::Register>::Value);

    let writable = match (read_only, mask) {
        (true, Some(mask)) => return Err(Error::new_spanned(mask, "`ro` and `mask` conflict")),
        (true, None) => quote!(0u64),
        (false, Some(mask)) => quote!(::femu_bus::Word::to_u64({ let v: #word_ty = #mask; v })),
        (false, None) => quote!(u64::MAX),
    };
    let w1c = w1c.map_or(
        quote!(0u64),
        |bits| quote!(::femu_bus::Word::to_u64({ let v: #word_ty = #bits; v })),
    );
    let reset = reset.map_or(
        quote!(0u64),
        |val| quote!(::femu_bus::Word::to_u64({ let v: #word_ty = #val; v })),
    );

    if let Some(count) = count {
        if let Some(hook) = read_hook.or(write_hook).or(name_hook) {
            return Err(Error::new_spanned(
                hook,
                "an array of registers cannot have hooks",
            ));
        }
        return Ok(Member {
            constants: quote! {
                const #at_const: u64 = (#offset) as u64;
                const #len_const: u64 = #size * (#count) as u64;
            },
            read: quote! {
                for (index, register) in self.#name.iter().enumerate() {
                    let at = #at + index as u64 * #size;
                    access.supply(at, #size, ::femu_bus::Register::load(register));
                }
            },
            write: quote! {
                let unlocked = #unlocked;
                for (index, register) in self.#name.iter_mut().enumerate() {
                    let part = access.part(#at + index as u64 * #size, #size);
                    if let Some(part) = part.filter(|_| unlocked) {
                        let old = ::femu_bus::Register::load(register);
                        ::femu_bus::Register::store(register, part.apply(old, #writable, #w1c));
                    }
                }
            },
            storage: None,
            describe: quote!(return Some(format!("{}[{}]", #label, (offset - #at) / #size));),
            reset: quote! {
                let value = #reset;
                for register in self.#name.iter_mut() {
                    ::femu_bus::Register::store(register, value);
                }
            },
            name,
            at: at_const,
            len: len_const,
        });
    }

    let load = match read_hook {
        Some(hook) => quote!(::femu_bus::Word::to_u64(#hook(self))),
        None => quote!(::femu_bus::Register::load(&self.#name)),
    };
    let after_write = write_hook.map(|hook| quote!(#hook(self, #value::from_u64(old));));
    Ok(Member {
        constants: quote! {
            const #at_const: u64 = (#offset) as u64;
            const #len_const: u64 = #size;
        },
        read: quote! {
            if access.touches(#at, #len) {
                let value = #load;
                access.supply(#at, #len, value);
            }
        },
        write: quote! {
            if let Some(part) = access.part(#at, #len).filter(|_| #unlocked) {
                let old = ::femu_bus::Register::load(&self.#name);
                ::femu_bus::Register::store(&mut self.#name, part.apply(old, #writable, #w1c));
                #after_write
            }
        },
        storage: None,
        describe: match name_hook {
            Some(hook) => quote!(return Some(#hook(self));),
            None => quote!(return Some(::std::string::String::from(#label));),
        },
        reset: quote! {
            let value = #reset;
            ::femu_bus::Register::store(&mut self.#name, value);
        },
        name,
        at: at_const,
        len: len_const,
    })
}

fn block(index: usize, field: &syn::Field, args: Args) -> Result<Member> {
    let name = field.ident.clone().expect("named field");
    let label = name.to_string();
    let (at_const, len_const) = (format_ident!("AT_{index}"), format_ident!("LEN_{index}"));
    let (at, len) = (&quote!(Self::#at_const), &quote!(Self::#len_const));
    let Args {
        offset,
        mut options,
    } = args;
    let Some(length) = options.value("len")? else {
        return Err(Error::new_spanned(field, "a block needs `len = <bytes>`"));
    };
    options.finish()?;

    // An array of blocks is laid out back to back.
    if let Type::Array(array) = &field.ty {
        let count = &array.len;
        let size = quote!(((#length) as u64));
        let each = quote! {
            for (index, device) in self.#name.iter_mut().enumerate()
        };
        return Ok(Member {
            constants: quote! {
                const #at_const: u64 = (#offset) as u64;
                const #len_const: u64 = #size * (#count) as u64;
            },
            read: quote!(#each { access.forward(#at + index as u64 * #size, #size, device); }),
            write: quote!(#each { access.forward(#at + index as u64 * #size, #size, device); }),
            storage: Some(quote! {
                let at = offset - #at;
                return ::femu_bus::Device::storage_only(
                    &self.#name[(at / #size) as usize],
                    at % #size,
                );
            }),
            describe: quote! {
                let index = (offset - #at) / #size;
                return ::femu_bus::Device::name(&self.#name[index as usize], (offset - #at) % #size)
                    .map(|inner| format!("{}[{index}].{inner}", #label));
            },
            reset: quote!(#each { ::femu_bus::Device::reset(device); }),
            name,
            at: at_const,
            len: len_const,
        });
    }
    Ok(Member {
        constants: quote! {
            const #at_const: u64 = (#offset) as u64;
            const #len_const: u64 = (#length) as u64;
        },
        read: quote!(access.forward(#at, #len, &mut self.#name);),
        write: quote!(access.forward(#at, #len, &mut self.#name);),
        storage: Some(quote! {
            return ::femu_bus::Device::storage_only(&self.#name, offset - #at);
        }),
        // A byte the nested device has no name for stays unnamed, so the log
        // shows its offset in the outermost device.
        describe: quote! {
            return ::femu_bus::Device::name(&self.#name, offset - #at)
                .map(|inner| format!("{}.{}", #label, inner));
        },
        reset: quote!(::femu_bus::Device::reset(&mut self.#name);),
        name,
        at: at_const,
        len: len_const,
    })
}

fn expand(input: DeriveInput) -> Result<Tokens> {
    let Data::Struct(data) = &input.data else {
        return Err(Error::new_spanned(
            &input,
            "Device can only be derived for a struct",
        ));
    };
    let Fields::Named(fields) = &data.fields else {
        return Err(Error::new_spanned(&input, "Device needs named fields"));
    };

    let mut fill = None;
    let mut after_reset = None;
    for attr in input
        .attrs
        .iter()
        .filter(|attr| attr.path().is_ident("device"))
    {
        let mut options: Options = attr.parse_args()?;
        if let Some(value) = options.value("fill")? {
            fill = Some(value);
        }
        if let Some(hook) = options.value("reset")? {
            after_reset = Some(quote!(#hook(self);));
        }
        options.finish()?;
    }

    let mut members = Vec::new();
    let mut rest = None;
    for field in &fields.named {
        for attr in &field.attrs {
            let index = members.len();
            if attr.path().is_ident("rest") {
                attr.meta.require_path_only()?;
                if rest.replace(&field.ident).is_some() {
                    return Err(Error::new_spanned(field, "only one field can be `#[rest]`"));
                }
            } else if attr.path().is_ident("reg") {
                members.push(register(index, field, attr.parse_args()?)?);
            } else if attr.path().is_ident("block") {
                members.push(block(index, field, attr.parse_args()?)?);
            }
        }
    }

    if let (Some(fill), Some(_)) = (&fill, &rest) {
        let message = "`#[rest]` already says what unclaimed bytes read as";
        return Err(Error::new_spanned(fill, message));
    }
    let fill = fill.map_or(quote!(0u8), |value| quote!({ let v: u8 = #value; v }));

    let ty = &input.ident;
    let (impl_generics, ty_generics, where_clause) = input.generics.split_for_impl();

    // Two members claiming the same byte is a mistake in the register map.
    let mut overlaps = Vec::new();
    for (i, a) in members.iter().enumerate() {
        for b in &members[i + 1..] {
            let (a_at, a_len, b_at, b_len) = (&a.at, &a.len, &b.at, &b.len);
            let message = format!("`{}` and `{}` overlap", a.name, b.name);
            overlaps.push(quote! {
                assert!(
                    Self::#a_at + Self::#a_len <= Self::#b_at
                        || Self::#b_at + Self::#b_len <= Self::#a_at,
                    #message
                );
            });
        }
    }
    // A constant of a generic type is only evaluated where it is used, so
    // without generics the check is also forced here, at the definition.
    let eager_check = input
        .generics
        .params
        .is_empty()
        .then(|| quote!(const _: () = #ty::OVERLAP_CHECK;));

    let constants = members.iter().map(|m| &m.constants);
    let reads = members.iter().map(|m| &m.read);
    let writes = members.iter().map(|m| &m.write);
    let resets = members.iter().map(|m| &m.reset);
    let storage = members.iter().map(|m| {
        let (at, len) = (&m.at, &m.len);
        let answer = m.storage.clone().unwrap_or(quote!(return false;));
        quote!(if offset >= Self::#at && offset - Self::#at < Self::#len { #answer })
    });
    let (finish, write_rest, rest_storage, rest_name, reset_rest) = match rest {
        Some(rest) => (
            quote!(access.finish_over(::femu_bus::Device::read(&mut self.#rest, offset, width))),
            quote!(::femu_bus::Device::write(&mut self.#rest, offset, width, value);),
            quote!(::femu_bus::Device::storage_only(&self.#rest, offset)),
            quote!(::femu_bus::Device::name(&self.#rest, offset)),
            quote!(::femu_bus::Device::reset(&mut self.#rest);),
        ),
        None => (
            quote!(access.finish(#fill)),
            quote!(),
            quote!(false),
            quote!(None),
            quote!(),
        ),
    };
    let describes = members.iter().map(|m| {
        let (at, len, describe) = (&m.at, &m.len, &m.describe);
        quote!(if offset >= Self::#at && offset - Self::#at < Self::#len { #describe })
    });
    Ok(quote! {
        const _: () = {
            #[allow(
                clippy::identity_op,
                reason = "generated register offsets include base + 0 terms"
            )]
            #[expect(
                clippy::allow_attributes,
                reason = "proc-macro output may not trigger identity_op on every caller"
            )]
            impl #impl_generics #ty #ty_generics #where_clause {
                #(#constants)*
                const OVERLAP_CHECK: () = { #(#overlaps)* };
            }
            #eager_check

            #[allow(
                clippy::identity_op,
                unused_variables,
                reason = "generated Device methods may have zero offsets or empty field lists"
            )]
            #[expect(
                clippy::allow_attributes,
                reason = "proc-macro output varies per caller struct"
            )]
            impl #impl_generics ::femu_bus::Device for #ty #ty_generics #where_clause {
                fn read(&mut self, offset: u64, width: ::femu_bus::Width) -> u64 {
                    let () = Self::OVERLAP_CHECK;
                    let mut access = ::femu_bus::block::Read::new(offset, width);
                    #(#reads)*
                    #finish
                }

                fn write(&mut self, offset: u64, width: ::femu_bus::Width, value: u64) {
                    let () = Self::OVERLAP_CHECK;
                    #write_rest
                    let access = ::femu_bus::block::Write::new(offset, width, value);
                    #(#writes)*
                }

                fn storage_only(&self, offset: u64) -> bool {
                    #(#storage)*
                    #rest_storage
                }

                fn name(&self, offset: u64) -> Option<::std::string::String> {
                    #(#describes)*
                    #rest_name
                }

                fn reset(&mut self) {
                    #reset_rest
                    #(#resets)*
                    #after_reset
                }
            }
        };
    })
}

#[proc_macro_derive(Device, attributes(device, reg, block, rest))]
pub fn derive_device(input: TokenStream) -> TokenStream {
    let input = parse_macro_input!(input as DeriveInput);
    expand(input)
        .unwrap_or_else(Error::into_compile_error)
        .into()
}
